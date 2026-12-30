"""只读地面站本地 control.yaml。校验共用参数，各层只要求自己需要的额外配置。"""

from __future__ import annotations

import math
from pathlib import Path

import yaml


def require_values(params, positive, nonnegative=()):
    """拒绝无效量，避免把缺项或布尔值当成有效的控制参数。"""
    for name in (*positive, *nonnegative):
        value = params.get(name)
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value < 0
            or (value == 0 and name in positive)
        ):
            raise ValueError(f"参数 {name} 缺失或无效")


def load_profile(path: Path) -> dict:
    """仅验证两层共用的推力和加速度约束。参考速度、加速度默认值与节点一致。"""
    try:
        p = yaml.safe_load(path.read_text(encoding="utf-8"))["/**"]["ros__parameters"]
        if not isinstance(p, dict):
            raise TypeError("ros__parameters 格式错误")
        require_values(
            p,
            (
                "gravity",
                "thrust_ratio",
                "hover_throttle",
                "min_total_acceleration_z",
                "max_tilt_degrees",
                "max_acceleration_xy",
                "max_acceleration_z",
            ),
        )
        if not (
            p["hover_throttle"] < 1 < p["thrust_ratio"]
            and p["max_tilt_degrees"] < 90
            and p["min_total_acceleration_z"] < p["gravity"]
        ):
            raise ValueError("推力或倾角参数无效")
        for axis in ("xy", "z"):
            for quantity in ("velocity", "acceleration"):
                p.setdefault(f"s_curve_max_{quantity}_{axis}", p.get(f"straight_max_{quantity}_{axis}"))
        return p
    except (KeyError, TypeError, OSError, yaml.YAMLError, ValueError, OverflowError) as exc:
        raise ValueError(f"无法使用 {path.parent.name} 控制档案：{exc}") from exc
