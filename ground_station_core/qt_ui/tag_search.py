"""新旧航点执行区共用的单次寻码开关、净空提醒和机载进度。"""

from PySide6.QtWidgets import QCheckBox, QLabel

from ..models import VehicleSnapshot
from .theme import COLORS

# 两版界面均按机载允许的最大范围提示，短航段和较小的机型配置仍会裁剪目标。
_SEARCH_RANGE = "单侧搜索目标最远 1.00 m，含停车余量的单侧上限为 1.12 m。"
SEARCH_WARNING = (
    "已启用自动寻码。校准点到点未见码时可能沿原入点航段向前或向后移动。"
    f"{_SEARCH_RANGE}"
    "请现场核实入段轴线前后净空，方向与机头朝向无关。\n\n"
)
# 与机载阶段对应，不能从偏移正负推断换向后的运动方向。
SEARCH_PHASES = {
    "enroute": "途中观察", "observe": "入点观察", "forward": "向前寻码",
    "backward": "向后寻码", "braking": "寻码制动", "recheck": "停车复核",
    "sampling": "校准采样", "fusion": "等待融合", "failed": "寻码失败",
}


def tag_search_checkbox() -> QCheckBox:
    """本次航线的执行选项，不写入文件或飞行策略。"""
    check = QCheckBox("自动寻码")
    check.setToolTip(
        "仅对本次执行航线勾选的校准点生效，提交后自动关闭。\n"
        f"{_SEARCH_RANGE}启用前请核实原入点航段沿线前后净空。"
    )
    return check


def search_tone(phase: str) -> str:
    """顶栏与执行区以相同颜色区分运动、失败和普通观察。"""
    if phase == "failed":
        return "bad"
    return "warn" if phase in ("forward", "backward", "braking") else "active"


def tag_search_status(snapshot: VehicleSnapshot, label: QLabel) -> str:
    """将运动阶段置于单行状态首部，方向及有符号偏移直接取自机载回报。"""
    phase = snapshot.tag_search_phase
    style = ""
    tone = search_tone(phase)
    if tone == "bad":
        style = f"color: {COLORS['danger']}; background: {COLORS['danger_soft']}; font-weight: bold"
    elif tone == "warn":
        style = f"color: {COLORS['warning']}; background: {COLORS['warning_soft']}; font-weight: bold"
    if label.styleSheet() != style:
        label.setStyleSheet(style)
    if phase in ("idle", ""):
        return ""
    parts = [SEARCH_PHASES.get(phase, phase)]
    if snapshot.tag_search_id >= 0:
        parts.append(f"Tag {snapshot.tag_search_id}")
    if phase == "failed":
        parts.append(snapshot.tag_search_detail)
        if snapshot.tag_search_id < 0:
            return " · ".join(filter(None, parts))
    if phase != "enroute":
        parts.append(f"偏移 {snapshot.tag_search_offset_m:+.2f} / 上限 {snapshot.tag_search_limit_m:.2f} m")
    parts.append("途中已见" if snapshot.tag_search_seen else "途中未见")
    if phase != "failed":
        parts.append(snapshot.tag_search_detail)
    return " · ".join(filter(None, parts))
