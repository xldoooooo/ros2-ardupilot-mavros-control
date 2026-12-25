"""两版地面站共用的机载服务重启、定位模式切换与重连确认。"""

import time

from PySide6.QtWidgets import QPushButton

from ..event_log import LogLevel
from ..models import VehicleSnapshot


class NavigationRestartMixin:
    """通过原有定位服务重启飞行栈，不发送飞控热重启命令。"""

    # Odin 启动与地图加载有时需要超过一分钟。
    _NAVIGATION_RESTART_TIMEOUT_SECONDS = 120.0

    def _make_restart_onboard_button(self) -> QPushButton:
        """创建与飞控重启相邻的维护入口。"""
        button = QPushButton("重启机载服务")
        button.setProperty("role", "danger")
        button.setProperty("compact", True)
        button.setToolTip("落地、未解锁且空闲时，按当前定位模式重启机载控制和 Odin。飞控保持运行。")
        button.setEnabled(False)
        button.clicked.connect(self._restart_onboard)
        return button

    def _can_switch_navigation(self, snapshot: VehicleSnapshot) -> bool:
        """沿用实机待机和控制权检查。"""
        return bool(
            self._connection_mode == "hardware" and self._availability.reboot_fcu
            and not self._pending_commands and self._navigation_switch_target is None
            and snapshot.on_ground and not snapshot.armed and not snapshot.controller_active
        )

    def _can_restart_onboard(self, snapshot: VehicleSnapshot) -> bool:
        """确认前后检查最新会话和任务状态，机载脚本还会独立复核。"""
        return (
            self._can_switch_navigation(snapshot)
            and snapshot.onboard_available and snapshot.connected and snapshot.control_authority
            and snapshot.navigation_frame in {"odom", "map"}
            and snapshot.local_position_valid and not snapshot.calibration_active
            and not snapshot.waypoint_count and not self._hardware_maintenance_active
            and self._upstream_countdown is None and getattr(self, "_waypoint_confirmation", None) is None
        )

    def _restart_onboard(self) -> None:
        """重新请求当前模式，让机载工作进程执行完整的停启流程。"""
        self._refresh()
        snapshot = self._ros.snapshot()
        if not self._can_restart_onboard(snapshot):
            return
        target = snapshot.navigation_frame
        if not self._confirm_action(
            "重启机载服务",
            f"确认按当前 {target} 模式重启机载控制、MAVROS、Odin 和正在运行的避障服务？\n"
            "飞控不会重启。连接会暂时中断，当前模式将保存为启动默认值。\n"
            "请将飞机放在起飞点并保持静止。恢复后请核对定位、原点和航点。",
            critical=True,
        ):
            return
        self._refresh()
        snapshot = self._ros.snapshot()
        if self._can_restart_onboard(snapshot) and snapshot.navigation_frame == target:
            self._begin_navigation_restart(target, same_mode=True)

    def _switch_navigation_mode(self) -> None:
        """切换任务坐标系时保留航点数值。"""
        snapshot = self._ros.snapshot()
        target = "map" if self.navigation_switch.isChecked() else "odom"
        self.navigation_switch.setChecked(snapshot.navigation_frame == "map")
        if not self._can_switch_navigation(snapshot):
            return
        if not self._confirm_action(
            "切换任务坐标系",
            f"确认切换到 {target}？\n\n机载控制服务、Odin 和正在运行的避障节点将退出后重启。"
            "请等待连接恢复并重新取得控制权。航点数值保持不变，"
            f"恢复后按 {target} 原点解释。map 模式要求已有重定位地图。",
        ):
            return
        if self._can_switch_navigation(self._ros.snapshot()):
            self._begin_navigation_restart(target, same_mode=False)

    def _begin_navigation_restart(self, target: str, *, same_mode: bool) -> None:
        """发出单次服务请求，服务受理后继续等待实际重连。"""
        self._navigation_switch_target = target
        self._navigation_switch_started = time.monotonic()
        self._restart_same_mode = same_mode
        self._restart_disconnected = False
        self._pending_commands.add("navigation_mode")
        action = "重启机载服务" if same_mode else f"切换到 {target}"
        message = f"正在{action}，等待机载连接和控制权恢复…"
        self._events.warn("navigation", message)
        self.activity_banner.set_message(message, LogLevel.WARN, state="busy")
        self._ros.request_navigation_mode(target)
        self._refresh()

    def _refresh_navigation_restart(self, snapshot: VehicleSnapshot) -> None:
        """同模式时旧节点也符合目标模式，必须先看到断连再确认恢复。"""
        target = self._navigation_switch_target
        if target is not None:
            elapsed = time.monotonic() - self._navigation_switch_started
            # 快速重启可能短于遥测过期时间，新控制节点尚未取得租约时也能识别断开。
            if not snapshot.onboard_available or not snapshot.connected or not snapshot.lease_active:
                self._restart_disconnected = True
            if elapsed > 1.0 and snapshot.status_message.startswith("定位切换失败："):
                self._finish_navigation_restart(snapshot.status_message, success=False)
            elif (elapsed > 1.0 and snapshot.onboard_available and snapshot.connected
                  and snapshot.navigation_frame == target and snapshot.control_authority
                  and (not self._restart_same_mode or (self._restart_disconnected and snapshot.navigation_ready))):
                message = (f"机载服务已重新连接并恢复控制权，请核对 {target} 定位和原点"
                           if self._restart_same_mode else f"已恢复 {target} 机载连接与控制权；航点数值保持不变")
                self._finish_navigation_restart(message, success=True)
            elif elapsed > self._NAVIGATION_RESTART_TIMEOUT_SECONDS:
                self._finish_navigation_restart("未能确认机载重连，请检查机载服务和控制权", success=False)
        self.restart_onboard_button.setEnabled(self._can_restart_onboard(snapshot))
        self.navigation_switch.setChecked(snapshot.navigation_frame == "map")
        self.navigation_switch.setEnabled(self._can_switch_navigation(snapshot))

    def _finish_navigation_restart(self, message: str, *, success: bool) -> None:
        """释放本地互锁并保留恢复或失败记录。"""
        self._navigation_switch_target = None
        self._pending_commands.discard("navigation_mode")
        if success:
            self._events.info("navigation", message)
            self.activity_banner.set_message(message, LogLevel.INFO, state="success")
        else:
            self._events.warn("navigation", message)
            self.activity_banner.set_message(message, LogLevel.WARN)
