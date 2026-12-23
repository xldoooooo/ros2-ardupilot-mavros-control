"""Per-aircraft line vision settings, loaded once before camera acquisition."""
import logging
import math
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class LineSettings:
    """Physical target and image processing budget, independent of camera calibration."""

    tape_width_mm: float = 15.0  # Nominal physical width, before perspective projection.
    processing_rate_hz: float = 15.0  # Selection rate, not the UVC stream rate.
    image_scale: float = 0.25  # Linear scale for candidate search only.
    roi_enabled: bool = True

    def __post_init__(self):
        for key in ("tape_width_mm", "processing_rate_hz", "image_scale"):
            value = getattr(self, key)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} 必须为有限正数")
        if self.image_scale > 1:
            raise ValueError("image_scale 不能超过 1")
        if not isinstance(self.roi_enabled, bool):
            raise TypeError("roi_enabled 必须为布尔值")


def load_settings(directory: Path) -> LineSettings:
    """Support older profiles without a file. Never silently ignore a malformed width."""
    path = directory / "line_follow.yaml"
    try:
        values = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(values, dict):
            raise TypeError("需要 YAML 键值表")
        return LineSettings(**values)
    except FileNotFoundError:
        logging.getLogger(__name__).warning("未找到 %s，使用默认巡线配置（15 mm）", path)
        return LineSettings()
    except (TypeError, ValueError, yaml.YAMLError) as exc:
        raise ValueError(f"{path} 配置错误：{exc}") from exc
