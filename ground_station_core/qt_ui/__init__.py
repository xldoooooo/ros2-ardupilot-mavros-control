"""PySide6/Qt 地面站界面包。"""

from ..startup import using_legacy_ui

# 每个窗口进程只加载所选版本，旧版启动不需要 V5 预览或日志模块。
if using_legacy_ui():
    from .legacy import theme as active_theme
    from .legacy.main_window import GroundStationWindow
else:
    from . import theme as active_theme
    from .main_window import GroundStationWindow

__all__ = ["GroundStationWindow", "active_theme"]
