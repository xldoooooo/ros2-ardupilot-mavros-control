"""单次 Tag 停留段的帧准入、检测进度和质量估计。仅采样线程推进，不持有采集设备。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING

from .config import KeyframeSettings, QualitySettings
from .estimator import CorrectionEstimator, CorrectionSample, QualitySnapshot
from .geometry import PlanarCorrection

if TYPE_CHECKING:
    from .detector import DetectionBatch, PoseDetection


@dataclass(frozen=True)
class SamplingSnapshot:
    """可供状态投影读取的进度，检测完成与新样本入库是两次独立更新。"""

    last_image_stamp_ns: int = 0
    detected_tag_id: int = -1
    frames_processed: int = 0
    detections_total: int = 0
    quality: QualitySnapshot = field(default_factory=QualitySnapshot)


@dataclass(frozen=True)
class RejectedSample:
    """无 Tag 的高频拒绝仅累计计数。"""

    reason: str
    journal: bool = True


class SamplingRun:
    """每次任务独占估计器及检测时序，接收和接纳/拒绝总数由作业按事件累计。"""

    def __init__(
        self, target_id: int, quality: QualitySettings, keyframe: KeyframeSettings, *,
        first_calibration: bool = True,
    ) -> None:
        self._target_id = target_id
        self._estimator = CorrectionEstimator(quality, keyframe, first_calibration=first_calibration)
        self._progress = SamplingSnapshot()
        self._last_target = 0.0
        self._last_summary = 0.0
        self._first_sample_ns = 0
        self._convergence: tuple[float | None, float | None] = (None, None)

    def snapshot(self) -> SamplingSnapshot:
        return self._progress

    def begin_after(self, stamp_ns: int) -> None:
        """排除开流及镜头稳定阶段的帧。"""
        self._progress = replace(self._progress, last_image_stamp_ns=stamp_ns)

    def select_stamp(self, stamp_ns: int) -> bool:
        """只检测新帧，重复和倒序帧不改变最近采样时刻。"""
        if stamp_ns <= self._progress.last_image_stamp_ns:
            return False
        self.begin_after(stamp_ns)
        return True

    def record_processing(
        self, stamp_ns: int, duration_ms: float, *, age_ns: int, max_age_ms: float,
    ) -> RejectedSample | None:
        """超龄帧不计入检测耗时和已处理帧数。"""
        if not 0 <= age_ns <= max_age_ms * 1_000_000:
            return RejectedSample("选中帧检测后超过帧龄限制或采集时钟异常")
        self._estimator.record_processing(stamp_ns, duration_ms)
        return None

    def processed(self, detections: int) -> None:
        """匹配 raw 前先发布本帧检测统计和原有样本质量。"""
        previous = self._progress
        self._progress = replace(
            previous, frames_processed=previous.frames_processed + 1,
            detections_total=previous.detections_total + detections,
        )
        self.publish_quality(self._estimator.snapshot())

    def target(self, batch: DetectionBatch) -> PoseDetection | RejectedSample:
        """目标解码即结束首码等待，即使该帧随后未能解算位姿。"""
        if not batch.marker_ids:
            return RejectedSample("未检测到 Tag", journal=False)
        if self._target_id not in batch.marker_ids:
            return RejectedSample(f"检测到 {batch.marker_ids}，但预期 Tag {self._target_id}")
        self._last_target = time.monotonic()
        if self._target_id in getattr(batch, "ambiguous_ids", ()):
            return RejectedSample(f"同一 Tag {self._target_id} 在画面中有多个分离位置，重新检测")
        for detection in batch.detections:
            if detection.tag_id == self._target_id:
                return detection
        return RejectedSample("预期 Tag 解码成功但 PnP 求解失败")

    def check_first_tag_timeout(self, started: float, timeout_s: float) -> None:
        if self._last_target > 0.0:
            return
        if time.monotonic() - started > timeout_s:
            raise RuntimeError(f"{timeout_s:.1f}s 内未识别到预期 Tag {self._target_id}")

    def identified(self, detection: PoseDetection) -> None:
        self._progress = replace(self._progress, detected_tag_id=detection.tag_id)

    def measure(
        self, correction: PlanarCorrection, *, stamp_ns: int,
        reprojection_px: float, delta_ms: float, time_source: str, processing_ms: float,
        velocity: tuple[float, float, float],
    ) -> tuple[CorrectionSample, QualitySnapshot]:
        """在锁外计算新样本，调用方在原有锁内发布新质量与接纳事件。"""
        x, y, z = velocity
        sample = CorrectionSample(
            stamp_ns=stamp_ns,
            x_m=correction.x_m,
            y_m=correction.y_m,
            yaw_rad=correction.yaw_rad,
            tilt_rad=correction.tilt_rad,
            reprojection_error_px=reprojection_px,
            odom_match_error_ms=delta_ms,
            odom_time_source=time_source,
            processing_time_ms=processing_ms,
            odin_tag_x_m=correction.odin_tag_x_m,
            odin_tag_y_m=correction.odin_tag_y_m,
            odin_speed_mps=math.sqrt(x * x + y * y + z * z),
        )
        return sample, self._estimator.add(sample)

    def publish_quality(self, quality: QualitySnapshot) -> None:
        self._progress = replace(self._progress, quality=quality)

    def checkpoint(
        self, stamp_ns: int, now: float, started: float, *, first: bool, observe: bool,
    ) -> tuple[float, float] | None:
        """影子诊断与正式收敛均使用实际首个被接纳的图像时刻。"""
        if first:
            self._first_sample_ns = stamp_ns
        if not observe and not self._progress.quality.converged:
            return None
        times = now - started, (stamp_ns - self._first_sample_ns) / 1e9
        if self._progress.quality.converged:
            self._convergence = times
        return times if observe else None

    def convergence_times(self) -> tuple[float | None, float | None]:
        return self._convergence

    def summary_due(self, now: float, period: float) -> bool:
        if now - self._last_summary >= period:
            self._last_summary = now
            return True
        return False
