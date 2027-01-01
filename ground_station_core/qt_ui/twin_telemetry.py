"""Project existing station telemetry without taking ownership of any live client.
Display interpolation never mutates a snapshot or subtracts clocks from two machines.
"""

from __future__ import annotations

import hashlib
import math
import re
from urllib.parse import urlsplit

from PySide6.QtGui import QQuaternion

from ..models import VehicleSnapshot, VideoServiceSnapshot
from .preview_scene import (
    PREVIEW_TIMEOUT,
    attitude_rpy,
    body_rotation,
    task_pose,
    task_projection,
)
from .route_canvas import _MAX_BLEND_DISTANCE, _MAX_SAMPLE_GAP, _PLAYBACK_DELAY

# Only these reasons can cross the worker boundary, including when replaying a station log.
INVALID = {
    "conflict": "多个机载状态源冲突",
    "offline": "机载或飞控连接中断",
    "expired": "机载状态超时",
    "unready": "定位失效或未就绪",
    "pose": "任务坐标或姿态无效",
    "waiting": "等待同一坐标系的有效样本",
    "clock": "状态样本停更或接收时钟异常",
}


def aircraft_hint(video: VideoServiceSnapshot | None) -> str:
    """Return a display hint from the active service only, without exporting its address."""
    if (video is None or not video.service_available or video.state == "stale"
            or not isinstance(video.rtsp_url, str)):
        return ""
    try:
        url = urlsplit(video.rtsp_url)
    except ValueError:
        return ""
    match = re.fullmatch(r"/uav0(0[1-4])/(?:raw|rectified)", url.path)
    return match[1] if url.scheme == "rtsp" and url.hostname and match else ""


def _reason(snapshot: VehicleSnapshot, pose) -> str:
    """Use fixed labels. Device diagnostics may contain addresses and filenames."""
    if snapshot.endpoint_conflict:
        return INVALID["conflict"]
    if not snapshot.onboard_available or not snapshot.connected or snapshot.reboot_in_progress:
        return INVALID["offline"]
    if not 0 <= snapshot.status_age_seconds <= PREVIEW_TIMEOUT or snapshot.pose_age_seconds > PREVIEW_TIMEOUT:
        return INVALID["expired"]
    if not snapshot.local_position_valid or not snapshot.navigation_ready:
        return INVALID["unready"]
    if pose is None:
        return INVALID["pose"]
    return ""


def _reference(snapshot: VehicleSnapshot) -> list[float]:
    """Control references are always in FCU local, even on map missions."""
    target = snapshot.target_x, snapshot.target_y, snapshot.target_z
    if not snapshot.controller_active or not all(map(math.isfinite, target)):
        return []
    if snapshot.navigation_frame == "map":
        try:
            target = task_projection(snapshot.task_to_local)(target)
        except ValueError:
            return []
    return list(target)


def _localization(snapshot):
    """An odom correction can move the origin without changing the map name."""
    if snapshot.navigation_frame == "odom" and (snapshot.calibration_job_id or snapshot.calibration_active):
        return hashlib.sha256(f"{snapshot.calibration_job_id}/{int(snapshot.calibration_active)}".encode()).hexdigest()[:16]
    return ""


def command_segment(mode, identity):
    """Group references by command, without passing any client identity to the observer."""
    return hashlib.sha256(repr((mode, identity)).encode()).hexdigest()[:16]


def continuous(before: list, after: list, *intervals: float) -> bool:
    """Apply the same gap and relocation limits as the station canvas."""
    return (all(0 < dt <= _MAX_SAMPLE_GAP for dt in intervals)
            and math.dist(before[:3], after[:3]) < _MAX_BLEND_DISTANCE)


def same_stream(a: dict, b: dict) -> bool:
    """A valid station pair advances on every available clock."""
    intervals = [b["received"] - a["received"]]
    if bool(a["stamp_ns"]) != bool(b["stamp_ns"]):
        return False
    if a["stamp_ns"]:
        intervals.append((int(b["stamp_ns"]) - int(a["stamp_ns"])) / 1e9)
    return continuous(a["pose"], b["pose"], *intervals)


def blend_pose(before: list, after: list, fraction: float) -> list:
    """Interpolate on the shortest rotation arc, including across the ±π yaw wrap."""
    if fraction <= 0:
        return list(before)
    if fraction >= 1:
        return list(after)
    point = [a + (b - a) * fraction for a, b in zip(before[:3], after[:3])]
    rotation = QQuaternion.slerp(body_rotation(*before[3:]), body_rotation(*after[3:]), fraction)
    return [*point, *attitude_rpy(rotation)]


def project(snapshot: VehicleSnapshot, samples: tuple, now: float) -> dict:
    """Copy up to four contiguous preview_samples(0) from the selected snapshot's source."""
    frame = snapshot.navigation_frame
    name = snapshot.navigation_map
    # The event loop may consume receipts between snapshot() and preview_samples().
    # Respect a station-side veto, but take all stamped fields from one ControlStatus.
    reason = _reason(snapshot, task_pose(snapshot))
    if samples:
        newest = samples[-1][2]
        if (newest.navigation_frame, newest.navigation_map) == (frame, name):
            snapshot = newest
            reason = reason or _reason(newest, task_pose(newest))
    map_id = hashlib.sha256(name.encode()).hexdigest()[:16] if name else ""
    origin = _localization(snapshot)
    mode = snapshot.autopilot_mode
    history = []
    result = {
        "frame_id": frame if frame in ("odom", "map") else "unknown", "map_id": map_id,
        "mode": snapshot.active_mode.name, "autopilot": mode if re.fullmatch(r"[A-Za-z0-9 _-]{1,24}", mode) else "",
        "armed": snapshot.armed, "progress": [snapshot.waypoint_index, snapshot.waypoint_count],
        "origin_id": origin, "calibrating": snapshot.calibration_active,
        "command_id": command_segment(snapshot.active_mode.name, snapshot.active_command_identity),
        "pose_age_s": snapshot.pose_age_seconds if math.isfinite(snapshot.pose_age_seconds) else -1.,
        "velocity_age_s": snapshot.velocity_age_seconds if math.isfinite(snapshot.velocity_age_seconds) else -1.,
        "reference": [], "task_to_local": [], "samples": history, "reason": reason,
        "stamp_ns": "", "received": -1., "break_mono_ns": "",
    }
    samples = samples[-4:]
    for received, stamp, sample in samples:
        if (not math.isfinite(received) or received < 0
                or (sample.navigation_frame, sample.navigation_map) != (frame, name)
                or _localization(sample) != origin):
            history.clear()
            result.update(received=-1., stamp_ns="")
            continue
        # Retain provenance on invalid frames. Refreshing the UI is never a new arrival.
        stamp_ns = str(stamp) if stamp > 0 else ""
        duplicate = stamp_ns and stamp_ns == result["stamp_ns"]
        result.update(received=received, stamp_ns=stamp_ns)
        pose = task_pose(sample)
        if result["reason"] or duplicate or _reason(sample, pose):
            history.clear()
            continue
        velocity = sample.task_velocity if frame == "map" else sample.task_velocity_values
        if (sample.velocity_age_seconds > PREVIEW_TIMEOUT or velocity is None
                or len(velocity) != 3 or not all(map(math.isfinite, velocity))):
            velocity = ()
        row = {"received": received, "stamp_ns": stamp_ns, "pose": list(pose), "velocity": list(velocity)}
        if history and not same_stream(history[-1], row):
            history.clear()
        history.append(row)
    if not history:
        result["reason"] = result["reason"] or INVALID["waiting"]
    elif not 0 <= now - history[-1]["received"] <= PREVIEW_TIMEOUT:
        result["reason"] = INVALID["clock"]
    else:
        # A slow display might skip the invalid packet between two otherwise good poses.
        if len(history) < len(samples):
            result["break_mono_ns"] = str(round(history[0]["received"] * 1e9))
        result["reference"] = _reference(snapshot)
        if frame == "map":
            result["task_to_local"] = list(snapshot.task_to_local)
    return result


def current_sample(data: dict, now: float) -> bool:
    """Age vehicle measurements even when a record repeats the same received status."""
    if data["reason"] or not data.get("samples"):
        return False
    age = now - data["received"]
    return age >= 0 and age + max(0., data["pose_age_s"]) <= PREVIEW_TIMEOUT


def interpolate(data: dict, now: float) -> dict:
    """Delay only the pose and velocity. Mode, progress and invalidations apply immediately."""
    result = {key: data[key] for key in (
        "frame_id", "map_id", "mode", "autopilot", "armed", "progress",
        "pose_age_s", "velocity_age_s", "reference", "task_to_local", "reason", "break_mono_ns",
    )}
    origin = data.get("origin_id", "")
    result.update(pose=None, velocity=[], age_s=-1., stamp_ns=data["stamp_ns"], received_mono_ns="",
                  origin_id=origin, command_id=data.get("command_id", ""), calibrating=data.get("calibrating", False),
                  clock="ros_status", kind="estimate", segment=f"{data['frame_id']}-{data['map_id']}-{origin}")
    history = data["samples"]
    if data["received"] >= 0:
        age = now - data["received"]
        result.update(age_s=age if math.isfinite(age) and age >= 0 else -1.,
                      received_mono_ns=str(round(data["received"] * 1e9)))
    age = result["age_s"]
    if not current_sample(data, now):
        result.update(reference=[], reason=result["reason"] or INVALID["clock"])
        return result
    cursor = now - _PLAYBACK_DELAY
    before = after = history[0]
    for row in history[1:]:
        if cursor <= before["received"]:
            break
        after = row
        if cursor < row["received"]:
            break
        before = row
    fraction = 0.
    velocity = before["velocity"]
    if before is not after:
        fraction = (cursor - before["received"]) / (after["received"] - before["received"])
        velocity = [a + (b - a) * fraction for a, b in zip(velocity, after["velocity"])]
    if age + max(0., data["velocity_age_s"]) > PREVIEW_TIMEOUT:
        velocity = []
    result.update(pose=blend_pose(before["pose"], after["pose"], fraction), velocity=velocity,
                  pose_stamps_ns=[before["stamp_ns"], after["stamp_ns"]], fraction=fraction)
    return result
