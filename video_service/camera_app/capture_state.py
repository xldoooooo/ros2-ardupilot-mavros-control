"""摄像头单次采集的状态，独立于设备、子进程和界面。"""

from collections.abc import Callable
from datetime import datetime
from pathlib import Path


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


class CaptureRun:
    """独占一轮采集和原片封装的状态。采集退出后，文件可能还在校验。"""

    def __init__(self, recording_id: int = 0, last_recording: Path | None = None, *, started_ns: int = 0) -> None:
        self._id = recording_id
        self.started_ns = started_ns
        self._state = "starting" if recording_id else "stopped"
        self._stop_requested = False
        self._recording_state = "pending" if recording_id else "idle"
        self._error = ""
        self._partial: Path | None = None
        self._final: Path | None = None
        self._last_recording = last_recording
        self.progress = CaptureProgress()

    def next_run(self, *, started_ns: int = 0) -> "CaptureRun":
        """新一轮只继承最近发布的路径，不能把旧文件当作本次封装结果。"""
        return CaptureRun(self._id + 1, self._last_recording, started_ns=started_ns)

    @property
    def state(self) -> str:
        return self._state

    @property
    def error(self) -> str:
        return self._error

    @property
    def recording_id(self) -> int:
        return self._id

    @property
    def unexpected_exit(self) -> bool:
        """只有当前轮正在启动或采集、且没有主动关闭请求时才报告进程异常。"""
        return not self._stop_requested and self._state in {"starting", "running"}

    def reconfigured(self) -> None:
        """修改配置可退出采集故障态，已封装的结论和错误仍需可查。"""
        if self._state == "error":
            self._state = "stopped"

    def attach(self, final: Path, partial: Path) -> None:
        """采集进程启动后才对外报告本次录像的路径。"""
        self._final = final
        self._partial = partial

    def stream_ready(self) -> bool:
        """RTSP 就绪和镜头设置期间的异常退出优先于启动成功。"""
        if self._state == "error":
            return False
        self._state = "running"
        return True

    def interrupted(self, return_code: int, detail: str) -> None:
        """进程先退出时仍需尝试封装，不能推断原片也已损坏。"""
        self._state = "error"
        self._error = f"FFmpeg意外退出（{return_code}）：{detail}"

    def abort_start(self, message: str) -> None:
        """启动异常后开始清理，保留监控线程已记录的故障。"""
        self._stop_requested = True
        self._error = self._error or message

    def start_failed(self) -> None:
        """启动清理完成，继续保留本轮进度和封装结果供诊断。"""
        self._state = "error"
        self.progress.start_failed()

    def request_stop(self) -> None:
        self._state = "stopping"
        self._stop_requested = True

    def stop_failed(self) -> None:
        """未确认进程退出时保留本轮计时、封装状态和原始错误，允许再次关闭。"""
        self._state = "error"

    def stopped(self) -> None:
        """正常关闭清空进度，不清空原片交付所需的错误或路径。"""
        self._state = "stopped"
        self.progress = CaptureProgress()

    def begin_check(self) -> tuple[Path, Path] | None:
        """只领取一次已关闭文件的检查权，缺少路径时直接结束本轮。"""
        if self._recording_state != "pending":
            return None
        if self._partial is None or self._final is None:
            self._recording_state = "failed"
            return None
        self._recording_state = "checking"
        return self._partial, self._final

    def finish_check(self, error: str) -> None:
        """成功改名后才发布本轮路径，失败时保留 partial 和采集错误。"""
        if self._recording_state != "checking":
            return
        if error:
            self._error = "；".join(filter(None, (self._error, error)))
            self._recording_state = "failed"
        else:
            self._last_recording = self._final
            self._partial = None
            self._recording_state = "ready"

    def recording_status(self) -> dict:
        return {
            "recording_id": self._id,
            "recording_state": self._recording_state,
            "recording_error": self._error,
        }

    def files(self) -> dict[str, str]:
        """进入校验时撤下本轮目标路径，避免交付线程读取未确认的原片。"""
        return {
            "recording_file": str(self._final) if self._recording_state == "pending" and self._final else "",
            "partial_recording_file": str(self._partial) if self._partial else "",
            "last_recording_file": str(self._last_recording) if self._last_recording else "",
        }
