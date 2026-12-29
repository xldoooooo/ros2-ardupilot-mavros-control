"""上位机 WebSocket 通讯插件的稳定公共入口。"""

from typing import TYPE_CHECKING

from .models import (
    RawFrame,
    UpstreamAction,
    UpstreamCommand,
    UpstreamConnectionSnapshot,
    UpstreamStandbyPolicy,
)

if TYPE_CHECKING:
    from .service import UpstreamCommunicationService

__all__ = (
    "RawFrame",
    "UpstreamAction",
    "UpstreamCommand",
    "UpstreamCommunicationService",
    "UpstreamConnectionSnapshot",
    "UpstreamStandbyPolicy",
)


def __getattr__(name: str):
    """仅公共服务入口组装通信和交付适配器，任务模块不依赖它们。"""
    if name == "UpstreamCommunicationService":
        from .service import UpstreamCommunicationService

        return UpstreamCommunicationService
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
