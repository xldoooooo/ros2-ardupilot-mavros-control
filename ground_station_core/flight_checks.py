"""从同一机载快照生成飞行自检条目，供界面和实机起飞发送前复核。"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .config import HARDWARE_LOW_VOLTAGE, INTERFACE_VERSION
from .models import FlightMode, VehicleSnapshot, WaypointFlightStrategy


@dataclass(frozen=True)
class FlightCheck:
    """只有非空拒绝原因会阻止起飞，提示色本身不参与控制。"""

    name: str
    value: str
    reason: str = ""
    waiting: bool = False


def takeoff_voltage_reason(snapshot: VehicleSnapshot, connection_mode: str) -> str:
    """仅对落地实机的有效低电压生成起飞拒绝原因。"""
    voltage = snapshot.battery_voltage
    if (
        connection_mode == "hardware"
        and snapshot.on_ground
        and snapshot.battery_valid
        and math.isfinite(voltage)
        and 0.0 < voltage < HARDWARE_LOW_VOLTAGE
    ):
        return (
            f"电池电压 {voltage:.2f} V 低于阈值 {HARDWARE_LOW_VOLTAGE:.2f} V，"
            "落地状态禁止起飞"
        )
    return ""


def _height(snapshot: VehicleSnapshot) -> FlightCheck:
    """使用机载比较的 FCU local 和 extnav Z，不跨坐标系比较 GUI 读数。"""
    limit = snapshot.origin_height_tolerance_m
    if not math.isfinite(snapshot.external_z) or not math.isfinite(snapshot.z):
        return FlightCheck("高度一致性", "等待数据", "等待飞控与 Odin 高度更新", True)
    delta = abs(snapshot.z - snapshot.external_z)
    values = (f"飞控 {snapshot.z:+.2f} m   Odin {snapshot.external_z:+.2f} m"
              f"   差 {delta * 100:.1f} cm   限 {limit * 100:g} cm")
    if snapshot.height_ready:
        return FlightCheck("高度一致性", values)
    if delta > limit:
        return FlightCheck("高度一致性", values, f"高度基准不一致，差 {delta * 100:.1f} cm，限 {limit * 100:g} cm")
    return FlightCheck("高度一致性", values, f"等待高度持续一致 {snapshot.pose_timeout_seconds:g} 秒", True)


def flight_checks(
    s: VehicleSnapshot, *, hardware: bool, strategy: WaypointFlightStrategy,
    altitude: float | None, recovery_pending: bool = False,
) -> tuple[FlightCheck, ...]:
    """缺少唯一在线来源时不展示缓存读数。仿真不依赖实机原点和电压。"""
    if s.endpoint_conflict:
        return (FlightCheck("机载服务", "发布者冲突", "检测到多个机载状态发布者"),)
    if not s.onboard_available:
        return (FlightCheck("机载服务", "离线", "尚未连接机载控制服务", True),)
    if s.interface_version != INTERFACE_VERSION:
        return (FlightCheck("飞行接口", s.interface_version or "未知", f"接口版本不兼容，需要 {INTERFACE_VERSION}"),)

    items = [FlightCheck("机载服务", f"在线   v{s.interface_version}"),
             FlightCheck("控制权", "已获得" if s.control_authority else "未获得",
                         "" if s.control_authority else "当前地面站没有控制权")]
    if not s.connected or s.reboot_in_progress:
        detail = "重启恢复中" if s.reboot_in_progress else "未连接"
        return (*items, FlightCheck("飞控", detail, f"飞控{detail}", True))

    idle = s.active_mode is FlightMode.IDLE and not s.armed and not s.controller_active
    ground = idle and (not hardware or s.on_ground)
    state = "已落地 · 待机" if s.on_ground else "未确认落地"
    if not idle:
        state = f"{s.active_mode.value} · {'已解锁' if s.armed else '任务中'}"
    items.append(FlightCheck("飞控状态", state if hardware else s.active_mode.value,
                             "" if ground else f"当前不可起飞，{state}", waiting=not ground))
    if s.armed:
        return tuple(items)
    if hardware:
        voltage = s.battery_voltage
        if s.battery_valid and math.isfinite(voltage) and voltage > 0:
            items.append(FlightCheck("电池电压", f"{voltage:.2f} V   最低 {HARDWARE_LOW_VOLTAGE:g} V",
                                     takeoff_voltage_reason(s, "hardware")))
        else:
            items.append(FlightCheck("电池电压", "无有效读数", waiting=True))
        if s.origin_height_tolerance_m > 0:
            items.append(_height(s))
        elif not s.height_ready:
            items.append(FlightCheck("高度一致性", "等待机载回读", "缺少机载自检状态", True))
        items.append(FlightCheck("消息频率", "已配置" if s.message_rates_configured else "未确认",
                                 "" if s.message_rates_configured else "等待飞控消息频率配置",
                                 waiting=not s.message_rates_configured))
        confirmed = s.origin_confirmed and not s.origin_pending and not recovery_pending
        items.append(FlightCheck("GPS 原点", "已确认" if confirmed else ("确认中" if s.origin_pending else "待确认"),
                                 "" if confirmed else "等待本次连接的 GPS 原点确认", waiting=not confirmed))
        items.append(FlightCheck("Home 高度", "已收到" if s.home_altitude_received else "未收到",
                                 "" if s.home_altitude_received else "等待飞控 Home 相对高度",
                                 waiting=not s.home_altitude_received))
    ages = [f"{v*1000:.0f}" if v >= 0 else "—" for v in (s.pose_age_seconds, s.velocity_age_seconds)]
    items.append(FlightCheck("位置 / 速度", f"{ages[0]} / {ages[1]} ms   限 {s.pose_timeout_seconds * 1000:g} ms",
                             "" if s.local_position_valid else "本地位置或速度无效、超时"))
    items.append(FlightCheck("导航定位", s.navigation_frame if s.navigation_ready else s.navigation_detail,
                             "" if s.navigation_ready else (s.navigation_detail or "等待定位就绪")))
    options = str(s.guid_options) if s.guid_options >= 0 else "—"
    hover = f"{s.mot_thst_hover:.3f}" if math.isfinite(s.mot_thst_hover) else "—"
    items.append(FlightCheck("推力参数", f"GUID_OPTIONS {options}   悬停推力 {hover}",
                             "" if s.thrust_mode_verified else "请核对 GUID_OPTIONS 位 3 和 MOT_THST_HOVER"))
    items.append(FlightCheck("姿态发布", "冲突" if s.setpoint_conflict else "正常",
                             "检测到姿态 setpoint 发布者冲突" if s.setpoint_conflict else ""))
    if s.vehicle_abnormal:
        items.append(FlightCheck("任务异常", s.vehicle_abnormal_reason, s.vehicle_abnormal_reason or "无人机状态异常"))
    items.append(FlightCheck("飞行策略", strategy.label, s.strategy_error(strategy)))
    if hardware and altitude is not None and s.navigation_ready and s.local_position_valid:
        low, high = s.minimum_takeoff_z, s.maximum_takeoff_z
        valid = low < high and low <= altitude <= high
        bounds = f"{low:.2f} ～ {high:.2f} m" if low < high else "无法换算"
        items.append(FlightCheck("起飞目标 Z", f"{altitude:.2f} m   范围 {bounds}",
                                 "" if valid else f"请检查起飞目标 Z，允许范围 {bounds}"))
    return tuple(items)
