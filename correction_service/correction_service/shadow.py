"""Read-only comparison of early Tag estimates with the frozen production transform.

One bounded FIFO handles the three checkpoints and final comparison in order.
Only immutable estimates cross the queue. No camera, ROS or application clients.
"""

from __future__ import annotations

import json
import logging
import math
import queue
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

from .config import ServiceConfig
from .estimator import QualitySnapshot
from .geometry import wrap_angle
from .window import (
    CalibrationKeyframe,
    WindowCandidate,
    build_temporary_window,
    residual_under_correction,
)

# Accepted-frame checkpoints and minimum inlier spans in seconds at 10 Hz.
CHECKPOINTS = {12: 1.0, 14: 1.25, 16: 1.5}
FIRST_CHECKPOINT = min(CHECKPOINTS)
DISTANCES_M = (5, 15, 20)  # Radii about the official raw Tag center.
# Keep slow diagnostic warnings off the service's rotating file handler.
_LOG = logging.getLogger("tag_shadow")


def differences(early, reference, anchor):
    """Compare both SE(2) maps at the same raw point and bound every heading within each radius."""
    x, y, yaw = early
    rx, ry, ryaw = reference
    qx, qy = anchor
    dc = math.cos(yaw) - math.cos(ryaw)
    ds = math.sin(yaw) - math.sin(ryaw)
    dx = x - rx + dc * qx - ds * qy
    dy = y - ry + ds * qx + dc * qy
    angle = wrap_angle(yaw - ryaw)
    position = math.hypot(dx, dy)
    return {
        "dx_m": dx,
        "dy_m": dy,
        "position_delta_m": position,
        "yaw_delta_deg": math.degrees(angle),
        "bound_m": {str(r): position + 2 * r * abs(math.sin(angle / 2)) for r in DISTANCES_M},
    }


@dataclass
class ShadowRun:
    """One job's original map and window. Only the worker touches the result rows."""

    job_id: str
    tag_id: int
    session: str
    config: ServiceConfig
    window: tuple[CalibrationKeyframe, ...]
    window_size: int
    prior: WindowCandidate | None
    rows: dict[int, dict] = field(default_factory=dict, init=False)
    converged: dict[int, dict] = field(default_factory=dict, init=False)
    complete: threading.Event = field(default_factory=threading.Event, init=False)
    _next_sample: int = field(default=FIRST_CHECKPOINT, init=False)

    def _quality(self, count: int, s: QualitySnapshot) -> str:
        """Use the production snapshot with only the diagnostic count and span substituted."""
        q, k = self.config.quality, self.config.keyframe
        if s.diverged:
            return "diverged"
        if s.inlier_samples < count:
            return "insufficient_inliers"
        if s.span_seconds < CHECKPOINTS[count]:
            return "short_span"
        if s.independent_blocks < k.minimum_independent_blocks:
            return "insufficient_blocks"
        if s.odom_time_source == "mixed" or s.max_sync_motion_error_m > k.max_sync_motion_error_m:
            return "synchronization"
        if (
            s.odin_tag_position_std_m > q.max_position_std_m
            or s.odin_tag_position_range_m > q.max_position_range_m
            or s.effective_position_sigma_m > k.maximum_effective_sigma_m
        ):
            return "tag_center"
        if not self.window and (
            s.position_std_m > q.max_position_std_m
            or s.position_range_m > q.max_position_range_m
            or s.yaw_std_rad > q.max_yaw_std_rad
            or s.yaw_range_rad > q.max_yaw_range_rad
        ):
            return "single_tag_pose"
        return ""

    def checkpoint(self, count, s: QualitySnapshot, elapsed, capture, rejected, now):
        """Keep exact prefixes and the first qualifying sample for each policy, separately."""
        # A gap makes the first crossing unknowable. Do not silently report a later frame.
        if count != self._next_sample or self.complete.is_set():
            return
        started = time.thread_time()
        passed = [
            n for n in CHECKPOINTS if n <= count and n not in self.converged and not self._quality(n, s)
        ]
        if count not in CHECKPOINTS and not passed:
            self._next_sample += 1
            return
        # Only one fit is needed even if several policies converge on this frame.
        reason = ""
        pose = (s.x_m, s.y_m, s.yaw_rad)
        if self.window:
            tag = self.config.tags[self.tag_id]
            frame = CalibrationKeyframe(
                tag_id=self.tag_id,
                world_x_m=tag.x,
                world_y_m=tag.y,
                odin_x_m=s.odin_tag_x_m,
                odin_y_m=s.odin_tag_y_m,
                capture_start_ns=s.capture_start_ns,
                capture_end_ns=s.capture_end_ns,
                created_monotonic=now,
                created_ros_ns=s.capture_end_ns,
                samples_accepted=count,
                samples_rejected=rejected,
                independent_blocks=s.independent_blocks,
                position_std_m=s.odin_tag_position_std_m,
                effective_sigma_m=s.effective_position_sigma_m,
                reprojection_error_px=s.reprojection_error_px,
                odom_match_error_ms=s.odom_match_error_ms,
                max_sync_motion_error_m=s.max_sync_motion_error_m,
                correction_tilt_rad=s.tilt_rad,
                single_tag_yaw_rad=s.yaw_rad,
                odom_time_source=s.odom_time_source,
                odin_session_id=self.session,
                config_fingerprint=self.config.config_fingerprint,
                source_job_id=self.job_id,
            )
            settings = self.config.window
            if self.prior is not None:
                prior = (self.prior.x_m, self.prior.y_m, self.prior.yaw_rad)
                if residual_under_correction(frame, prior) > settings.max_prior_model_residual_m:
                    reason = "prior_residual"
            _, fit, _ = build_temporary_window(self.window, frame, self.window_size, settings)
            if not fit.valid:
                reason = reason or fit.reason
            pose = (fit.x_m, fit.y_m, fit.yaw_rad) if fit.valid else None
        row = {
            "at_sample": count,
            "eligible": not reason,
            "reason": reason,
            "correction": pose,
            "elapsed_s": elapsed,
            "capture_s": capture,
            "inliers": s.inlier_samples,
            "span_s": s.span_seconds,
            "blocks": s.independent_blocks,
            "rejected": rejected,
            "sigma_m": s.effective_position_sigma_m,
            "analysis_cpu_ms": (time.thread_time() - started) * 1000,
        }
        if count in CHECKPOINTS:
            failure = self._quality(count, s) or reason
            self.rows[count] = {**row, "reason": failure, "eligible": not failure}
        # Like production, stop testing a policy once quality passes, even if registration fails.
        for n in passed:
            self.converged[n] = row
        self._next_sample += 1
        if len(self.converged) == len(CHECKPOINTS):
            self.complete.set()

    def finish(self, path: Path, success, outcome, candidate, snapshot, count, elapsed, capture):
        """Write comparisons separately so diagnostic I/O never changes the authoritative journal."""
        reference = None
        anchor = (snapshot.odin_tag_x_m, snapshot.odin_tag_y_m) if candidate else None
        if candidate:
            reference = (candidate.x_m, candidate.y_m, candidate.yaw_rad)

        def compare(row):
            delta = None
            if reference and row.get("correction"):
                delta = differences(row["correction"], reference, anchor)
            saved = (
                elapsed - row["elapsed_s"] if delta and row["eligible"] and elapsed is not None else None
            )
            return {**row, "delta": delta, "saved_s": saved}

        rows = []
        for n, span in CHECKPOINTS.items():
            row = self.rows.get(n)
            if row is None:
                row = {"eligible": False, "reason": "not_reached" if count < n else "diagnostic_missing"}
            rows.append(
                {
                    "samples": n,
                    "min_span_s": span,
                    **compare(row),
                    "first_convergence": compare(self.converged[n]) if n in self.converged else None,
                }
            )
        stamp = datetime.now().astimezone()
        record = {
            "timestamp": stamp.isoformat(),
            "job_id": self.job_id,
            "tag_id": self.tag_id,
            "operation": "next" if self.window else "first",
            "journal": path.name,
            "config_fingerprint": self.config.config_fingerprint,
            "window_before": [frame.tag_id for frame in self.window],
            "diagnostic_complete": self.complete.is_set() or self._next_sample > count,
            "success": success,
            "outcome": outcome,
            "formal": {
                "samples": count,
                "inliers": snapshot.inlier_samples,
                "span_s": snapshot.span_seconds,
                "elapsed_s": elapsed,
                "capture_s": capture,
                "correction": reference,
                "anchor_xy_m": anchor,
            },
            "checkpoints": rows,
        }
        encoded = json.dumps(record, ensure_ascii=False, allow_nan=False)
        with path.with_name(f"shadow-{stamp:%Y%m%d}.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(encoded + "\n")


class ShadowWorker:
    """One daemon with a bounded backlog. Sampling never waits for diagnostics."""

    def __init__(self):
        self._queue = queue.Queue(maxsize=32)  # Enough to buffer two normal 24-sample jobs.
        self._overflow = threading.Event()
        self._thread = threading.Thread(target=self._run, name="tag-shadow", daemon=True)
        self._thread.start()

    def submit(self, fn, *args):
        """Discard a diagnostic on overload instead of stalling flight work."""
        try:
            self._queue.put_nowait((fn, args))
        except queue.Full:
            self._overflow.set()

    def _run(self):
        """Keep failures local to the affected checkpoint or log record."""
        while (task := self._queue.get()) is not None:
            fn, args = task
            try:
                if self._overflow.is_set():
                    self._overflow.clear()
                    _LOG.warning("Tag 快速收敛验证队列已满，部分诊断已跳过")
                fn(*args)
            except Exception:  # noqa: BLE001 - isolate every diagnostic failure from later jobs
                _LOG.exception("Tag 快速收敛验证失败，仅跳过诊断")

    def close(self):
        """Drain submitted work on normal shutdown, with a bounded wait on a stuck disk."""
        if not self._thread.is_alive():
            return
        try:
            self._queue.put(None, timeout=0.5)
        except queue.Full:
            _LOG.warning("Tag 快速收敛验证未完成，服务退出")
            return
        self._thread.join(timeout=1.0)
