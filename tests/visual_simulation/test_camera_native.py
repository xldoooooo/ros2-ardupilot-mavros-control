"""Reproduce the native, raw-MJPEG Tag check without hardware or ROS nodes."""

import math
from time import perf_counter

import cv2
import numpy as np
import pytest

from visual_simulation.camera import Renderer, load_camera
from visual_simulation.scene import load_scene


@pytest.mark.integration
def test_native_jpeg_pose_sweep():
    """Measure the real detector, IPPE and first solve on known poses, including +0.20 m."""
    from correction_service.config import DetectionSettings, Intrinsics, TagPose
    from correction_service.detector import AprilTagDetector
    from correction_service.geometry import compute_planar_correction

    source = load_camera("refresh")
    intrinsics = Intrinsics(source["width"], source["height"], np.array(source["K"]),
                            np.array(source["D"]), source["source"]["rms_px"])
    settings = DetectionSettings("tag36h11", 10, 1, True, 2.0, 10.0, True, roi_enabled=True)
    detector = AprilTagDetector(intrinsics, settings)
    tag = TagPose(0, 0, 0, 0, 0, 0.15)
    renderer = Renderer("standard", source)
    poses = np.random.default_rng(23).uniform(-1, 1, (100, 6))
    poses *= [0.15, 0.25, 0.20, 0.04, 0.04, 0.15]
    poses[:, 2] += 1.5
    values = []
    previous_threads = cv2.getNumThreads()
    try:
        cv2.setNumThreads(1)
        # Measure warm frames. Lookup table construction is a per-camera cost.
        renderer.jpeg([0, 0, 1.5, 0, 0, 0])
        for pose in poses:
            started = perf_counter()
            jpeg = renderer.jpeg(pose)
            rendered = perf_counter()
            corners = np.array(renderer.annotations(pose)["tags"][0]["corners"])
            labeled = perf_counter()
            batch = detector.detect_compressed(jpeg, {0: tag})
            assert batch.marker_ids == (0,)
            found, = batch.detections
            error_px = np.linalg.norm(corners[[2, 3, 0, 1]] - found.corners, axis=1)
            # Compose independent axis-angle matrices, then bias only the raw stream.
            raw = np.eye(4)
            for axis, angle in zip(np.eye(3), pose[3:], strict=True):
                raw[:3, :3] = cv2.Rodrigues(axis * angle)[0] @ raw[:3, :3]
            raw[:3, 3] = pose[:3] + [0, 0.2, 0]
            result = compute_planar_correction(found.camera_from_tag_standard, tag,
                                               np.array(source["T_fcu_camera"]), raw)
            residual = math.hypot(result.x_m, result.y_m + 0.2)
            # At the far end of the sweep the print spans about 200 pixels.
            # Allow one corner pixel and the production two-pixel reprojection limit.
            assert max(error_px) < 1
            assert found.reprojection_error_px < settings.max_reprojection_error_px
            assert residual < settings.max_reprojection_error_px * tag.size_m / 200
            assert abs(result.yaw_rad) < math.atan(settings.max_reprojection_error_px / 200)
            assert abs(math.degrees(result.tilt_rad)) < settings.max_correction_tilt_deg
            values.append([(rendered - started)*1000, (labeled - rendered)*1000,
                           batch.processing_time_ms, max(error_px), found.reprojection_error_px,
                           1000 * residual, abs(math.degrees(result.yaw_rad)),
                           1000 * math.dist(result.world_fcu[:2, 3], pose[:2])])
        # A blocked or missing print must not replay the previous successful frame.
        hidden = load_scene("standard")
        hidden["tags"][0]["occlusion"] = 1
        blank = Renderer(hidden, source).jpeg([0, 0, 1.5, 0, 0, 0])
        assert not detector.detect_compressed(blank, {0: tag}).detections
    finally:
        cv2.setNumThreads(previous_threads)
    columns = ("jpeg_ms", "label_ms", "detect_ms", "corner_px", "reprojection_px",
               "correction_mm", "yaw_deg", "single_fcu_mm")
    for p in (50, 95, 100):
        print(f"p{p}", dict(zip(columns, np.round(np.percentile(values, p, axis=0), 4), strict=True)))
