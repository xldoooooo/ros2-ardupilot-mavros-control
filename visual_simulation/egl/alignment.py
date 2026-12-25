"""Cross-check a single metric pose against actual GPU pixels, scan and body clearance."""

import cv2
import numpy as np

from ..camera import camera_transform
from ..geometry import boxes_at
from ..scanner import clearance, first_hits, scan


def verify_alignment(camera, pose, destination):
    """Keep the metric screen and a smaller screen with image context as separate probes."""
    result = _slide(camera, pose, destination, partial=False)
    result["partial"] = _slide(camera, pose, destination, partial=True)
    return result


def _slide(camera, pose, destination, *, partial):
    """Pass a virtual moving screen through the optical ray to the first plate."""
    mount = camera.lenses["gimbal"][0]
    axes, origin = camera_transform(pose, mount)
    number, target = camera.plates[0]
    sight = target - origin
    direction = sight / np.linalg.norm(sight)
    if (axes.T @ sight)[2] <= 0 or direction[1] < 0.95:
        raise ValueError("首点牌面应在云台前方且位于通道 +Y 侧")
    # Place the screen halfway along the sightline. Its -Y face must be
    # intercepted before either its X or Z faces at t=2.
    center = (target + origin) * 0.5
    # The original 24 cm screen can completely fill a close-range lens.
    # The second probe covers the target but leaves visible structure around it.
    span = min(0.18, 0.38 * (center[1] - origin[1])) if partial else 0.24
    prefix = "partial" if partial else "alignment"
    guide = {
        "id": "alignment-screen",
        "center": (center - [0.4, 0, 0]).tolist(),
        "size": [span, 0.04, span],
        "velocity_m_s": [0.4, 0, 0],
        "active_s": [1.0, 3.0],
    }
    boxes = [*camera.world["boxes"], guide]
    rows = []
    baseline = None
    camera.dynamic.append(guide)
    try:
        for t in (1.0, 2.0, 3.0):
            frame = camera.capture("gimbal", pose, t)[0]
            visible = number in camera.visible_plates(pose)
            if baseline is None:
                baseline = frame.copy()
            changed = float(np.mean(np.any(frame != baseline, axis=2)))
            if t == 2 and not changed:
                raise ValueError("遮挡深度变化未反映在相机像素上")
            if partial and not np.any(frame != frame[0, 0]):
                raise ValueError("局部遮挡画面为纯色")
            active = boxes_at(boxes, t)
            distance = first_hits(origin, direction[None], active)[0]
            if visible != (t != 2.0) or not np.isfinite(distance):
                raise ValueError(
                    f"遮挡状态与首交不一致 t={t} visible={visible} range={distance}"
                )
            if t == 2.0:
                expected = (center[1] - 0.02 - origin[1]) / direction[1]
                if not np.isclose(distance, expected, atol=1e-8, rtol=0):
                    raise ValueError("光轴与已知挡板前表面的射线首交不一致")
            # Test a co-located single lidar ray. Use a distinct estimate to
            # catch a registration code path that accidentally reuses truth.
            estimate = np.array(pose, dtype=float)
            estimate[0] += 0.12
            body, _ = camera_transform(pose, np.eye(4))
            lidar = {
                "offset": mount[:3, 3],
                "rpy_deg": [0, 0, 0],
                "range_m": 50.0,
                "noise_m": 0,
            }
            cloud = scan(
                pose,
                estimate,
                (direction @ body)[None],
                active,
                lidar,
                np.random.default_rng(1),
            )
            hit = origin + direction * distance
            if cloud.shape != (1, 3) or not np.allclose(
                cloud[0], hit + [0.12, 0, 0], atol=1e-6, rtol=0
            ):
                raise ValueError("首交点未按独立的 +0.12 m 定位偏差配准")
            gap = clearance([{"pose": pose, "t": t}], boxes, camera.world.get("body"))
            rows.append(
                {
                    "t": t,
                    "visible": visible,
                    "changed_fraction": changed,
                    "ray_m": float(distance),
                    "hit": hit.tolist(),
                    "registered": cloud[0].tolist(),
                    "body": gap,
                }
            )
            if not cv2.imwrite(str(destination / f"{prefix}-{int(t)}.png"), frame):
                raise OSError("无法写入 EGL 遮挡对照")
    finally:
        camera.dynamic.pop()
    if not rows[0]["ray_m"] > rows[1]["ray_m"] or rows[2]["ray_m"] != rows[0]["ray_m"]:
        raise ValueError("挡板移除后射线首交未恢复")
    return {
        "pose": pose,
        "origin": origin.tolist(),
        "plate": number,
        "screen": guide,
        "samples": rows,
    }
