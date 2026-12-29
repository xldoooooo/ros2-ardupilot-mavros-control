"""摄像头单次采集的状态，独立于设备、子进程和界面。"""

from collections.abc import Callable
from datetime import datetime


# 沿用原面板的采样窗口，过短的墙钟间隔不能用于估算吞吐。
_MIN_SAMPLE_SECONDS = 0.2


class CaptureProgress:
    """用 FFmpeg 的首个有效媒体时间建立基线，按墙钟时间估算采集帧率。"""

    def __init__(self) -> None:
        self._values: dict[str, str] = {}
        self._baseline: tuple[float, float] | None = None
        self._started_at: datetime | None = None
        self._started_monotonic: float | None = None

    def start(self, started_at: datetime, monotonic: float) -> None:
        """从采集进程拉起前计时，包含 RTSP 就绪探测期间已采集的帧。"""
        self._started_at = started_at
        self._started_monotonic = monotonic

    def start_failed(self) -> None:
        """启动失败后停止计时，保留已收到的诊断进度直到显式停止。"""
        self._started_at = self._started_monotonic = None

    def _integer(self, key: str) -> int:
        try:
            return int(self._values.get(key, "0"))
        except ValueError:
            return 0

    def observe(self, key: str, value: str, clock: Callable[[], float]) -> None:
        """记录一项机器可读进度，忽略缺失、无效或零值基线。"""
        self._values[key] = value
        if key == "out_time_us" and self._baseline is None:
            media_seconds = self._integer(key) / 1_000_000.0
            if media_seconds > 0.0:
                self._baseline = media_seconds, clock()

    def status(self, fps: float, clock: Callable[[], float]) -> dict:
        """返回独立的进度快照，保留媒体时长和真实运行时长的区别。"""
        elapsed = 0.0
        if self._started_monotonic is not None:
            elapsed = max(0.0, clock() - self._started_monotonic)
        frame = self._integer("frame")
        media_elapsed = self._integer("out_time_us") / 1_000_000.0
        if frame <= 0 and media_elapsed > 0.0:
            # FFmpeg stream-copy 时 frame 恒为 0；按逐包 setts 生成的媒体时间还原包数。
            frame = int(round(media_elapsed * fps))
        measured_fps = 0.0
        if self._baseline is not None and media_elapsed > self._baseline[0]:
            media_start, sample_start = self._baseline
            sample_elapsed = max(0.0, clock() - sample_start)
            if sample_elapsed > _MIN_SAMPLE_SECONDS:
                measured_fps = (media_elapsed - media_start) * fps / sample_elapsed
        elif frame and elapsed > _MIN_SAMPLE_SECONDS:
            measured_fps = frame / elapsed
        return {
            "started_at": self._started_at.isoformat(timespec="seconds") if self._started_at else "",
            "elapsed_seconds": elapsed,
            "media_elapsed_seconds": media_elapsed,
            "frame": frame,
            "measured_fps": measured_fps,
            "bitrate": self._values.get("bitrate", ""),
            "speed": self._values.get("speed", ""),
        }
