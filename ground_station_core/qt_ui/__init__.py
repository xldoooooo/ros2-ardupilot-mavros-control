"""PySide6/Qt 地面站界面包。"""

from typing import TYPE_CHECKING

from . import theme as active_theme

if TYPE_CHECKING:
    from .main_window import GroundStationWindow

__all__ = ["GroundStationWindow", "active_theme"]


def __getattr__(name: str):
    """媒体工具只依赖主题和窗口组件，避免反向装载飞行主窗。"""
    if name == "GroundStationWindow":
        from .main_window import GroundStationWindow

        return GroundStationWindow
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
