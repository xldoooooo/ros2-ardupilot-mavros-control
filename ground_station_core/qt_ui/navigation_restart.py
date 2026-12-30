"""ground_station 机载服务维护按钮和确认提示。"""

from PySide6.QtWidgets import QPushButton


def make_restart_onboard_button() -> QPushButton:
    """创建与飞控重启相邻的维护入口。"""
    button = QPushButton("重启机载服务")
    button.setProperty("role", "danger")
    button.setProperty("compact", True)
    button.setToolTip("落地、未解锁且空闲时，按当前定位模式重启机载控制和 Odin。飞控保持运行。")
    button.setEnabled(False)
    return button


def restart_prompt(target: str, *, same_mode: bool) -> tuple[str, str]:
    """同模式重启需要额外确认，切换坐标系保持原航点数值。"""
    if same_mode:
        return (
            "重启机载服务",
            f"确认按当前 {target} 模式重启机载控制、MAVROS、Odin 和正在运行的避障服务？\n"
            "飞控不会重启。连接会暂时中断，当前模式将保存为启动默认值。\n"
            "请将飞机放在起飞点并保持静止。恢复后请核对定位、原点和航点。",
        )
    return (
        "切换任务坐标系",
        f"确认切换到 {target}？\n\n机载控制服务、Odin 和正在运行的避障节点将退出后重启。"
        "请等待连接恢复并重新取得控制权。航点数值保持不变，"
        f"恢复后按 {target} 原点解释。map 模式要求已有重定位地图。",
    )
