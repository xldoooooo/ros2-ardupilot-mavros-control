"""可选服务的只读状态和时效判定。视频与避障后端各自持锁，不参与飞行快照替换。"""

from __future__ import annotations

import json
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import replace

from .models import AvoidanceBackendSnapshot, VideoCaptureEvent, VideoServiceSnapshot

# 可选后端管理器周期上报；缺失不参与原 CPU 飞行门控。
_BACKEND_STATUS_STALE_SECONDS = 5.0


class VideoTelemetry:
    """跨连接保留截图游标，只向读取者提供当前域的缓存。"""

    def __init__(self, *, clock: Callable[[], float] | None = None):
        self._clock = clock or time.monotonic
        self._lock = threading.RLock()
        self._snapshot = VideoServiceSnapshot()
        self._received_at = 0.0
        self._event_sequence = 0
        self._events: deque[VideoCaptureEvent] = deque(maxlen=512)

    def snapshot(self) -> VideoServiceSnapshot:
        """返回视频服务快照；transient 缓存超过三秒即标记为失联。"""
        with self._lock:
            snapshot = self._snapshot
            received_at = self._received_at
        age = max(0.0, self._clock() - received_at) if received_at else float("inf")
        if age > 3.0:
            return replace(
                snapshot,
                service_available=False,
                running=False,
                state="stale" if received_at else "unavailable",
                age_seconds=age,
            )
        return replace(snapshot, age_seconds=age)

    def captures_after(self, sequence: int) -> list[VideoCaptureEvent]:
        """按地面站本地序号增量返回截图完成事件。"""
        with self._lock:
            return [item for item in self._events if item.event_sequence > sequence]

    def reset(self, *, keep_captures: bool = False) -> None:
        """停机时保留最后一批回执供结算。新连接丢弃旧域缓存，事件序号保持单调。"""
        with self._lock:
            self._snapshot = VideoServiceSnapshot()
            self._received_at = 0.0
            if not keep_captures:
                self._events.clear()

    def update(self, message: object) -> None:
        """把独立 VideoStatus 原子转换为不污染飞控快照的本地状态。"""
        snapshot = VideoServiceSnapshot(
            service_available=bool(getattr(message, "service_available", False)),
            interface_version=str(getattr(message, "interface_version", "")),
            running=bool(getattr(message, "running", False)),
            state=str(getattr(message, "state", "unavailable")),
            rtsp_url=str(getattr(message, "rtsp_url", "")),
            video_directory=str(getattr(message, "video_directory", "")),
            image_directory=str(getattr(message, "image_directory", "")),
            current_video_path=str(getattr(message, "current_video_path", "")),
            last_video_path=str(getattr(message, "last_video_path", "")),
            last_image_path=str(getattr(message, "last_image_path", "")),
            last_error=str(getattr(message, "last_error", "")),
            age_seconds=0.0,
        )
        with self._lock:
            self._snapshot = snapshot
            self._received_at = self._clock()

    def add_capture(self, message: object) -> None:
        """为 ROS 截图结果分配地面站本地序号，供上位机投影增量消费。"""
        with self._lock:
            self._event_sequence += 1
            self._events.append(
                VideoCaptureEvent(
                    event_sequence=self._event_sequence,
                    source_id=str(getattr(message, "source_id", "")),
                    command_sequence=int(getattr(message, "sequence", 0)),
                    success=bool(getattr(message, "success", False)),
                    kind=int(getattr(message, "kind", 0)),
                    mission_sequence=int(getattr(message, "mission_sequence", 0)),
                    lease_generation=int(getattr(message, "lease_generation", 0)),
                    waypoint_index=int(getattr(message, "waypoint_index", 0)),
                    photo_no=str(getattr(message, "photo_no", "")),
                    path=str(getattr(message, "path", "")),
                    message=str(getattr(message, "message", "")),
                )
            )


class BackendTelemetry:
    """管理器回读与服务发现分别更新，失联时保留最后选择而不宣称就绪。"""

    def __init__(self, *, clock: Callable[[], float] | None = None):
        self._clock = clock or time.monotonic
        self._lock = threading.RLock()
        self._snapshot = AvoidanceBackendSnapshot()
        self._received_at = 0.0
        self._service_available = False

    def observe_service(self, is_ready: Callable[[], bool] | None) -> None:
        """与读取和清空受同一把锁保护，服务缺失不影响其他能力。"""
        with self._lock:
            self._service_available = bool(is_ready is not None and is_ready())

    def snapshot(self) -> AvoidanceBackendSnapshot:
        """返回独立管理器实际状态；失联只标记未知，不虚构已切回 CPU。"""
        with self._lock:
            snapshot = self._snapshot
            received_at = self._received_at
            service_available = self._service_available
        age = max(0.0, self._clock() - received_at) if received_at else float("inf")
        if age > _BACKEND_STATUS_STALE_SECONDS:
            return replace(
                snapshot, manager_available=False, available=False, ready=False,
                source="unknown" if received_at or snapshot.backend == "fpga" else snapshot.source,
                error=("后端管理器状态超时，保留最后选择；实际后端和求解来源待确认"
                       if received_at else snapshot.error),
                age_seconds=age,
            )
        return replace(
            snapshot, manager_available=service_available,
            ready=snapshot.ready and service_available,
            available=snapshot.available and service_available,
            error=(snapshot.error or "后端切换服务不可用；保留最后选择")
                  if not service_available else snapshot.error,
            age_seconds=age,
        )

    def update(self, message: object) -> None:
        """解析可选 JSON 状态；格式错误仅禁用 FPGA 选项。"""
        try:
            payload = json.loads(str(message.data))
            if (not isinstance(payload, dict) or payload.get("backend") not in {"cpu", "fpga"}
                    or not isinstance(payload.get("available"), bool)
                    or not isinstance(payload.get("ready"), bool)
                    or not isinstance(payload.get("error", ""), str)
                    or not isinstance(payload.get("source", ""), str)):
                raise ValueError("backend/available/ready/error/source 字段无效")
            if payload.get("source_confirmed", True) is False:
                # 管理器重启后的初值不是桥回读，不能把最后 FPGA 选择虚构为 CPU。
                with self._lock:
                    previous = self._snapshot
                payload = dict(payload, backend=previous.backend, ready=False, source="unknown",
                               error=payload.get("error") or "实际后端尚未确认，保留最后选择")
            snapshot = AvoidanceBackendSnapshot(
                backend=payload["backend"], available=payload["available"],
                ready=payload["ready"], error=payload.get("error", ""),
                source=payload.get("source", ""),
            )
            received_at = self._clock()
        except (AttributeError, TypeError, ValueError) as exc:
            with self._lock:
                previous = self._snapshot
            snapshot = replace(
                previous, manager_available=False, available=False, ready=False,
                source="unknown", error=f"后端状态无效，保留最后选择：{exc}",
            )
            received_at = 0.0
        with self._lock:
            self._snapshot = snapshot
            self._received_at = received_at

    def reset(self) -> None:
        """跨 ROS 环境时清除选择回读，不把 FPGA 偏好带入下一次连接。"""
        with self._lock:
            self._snapshot = AvoidanceBackendSnapshot()
            self._received_at = 0.0
            self._service_available = False
