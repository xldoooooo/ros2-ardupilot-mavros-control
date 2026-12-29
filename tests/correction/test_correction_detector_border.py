"""印刷外框与多 Tag 画面的检测回归；角点与目标尺寸必须保持正确。"""

from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest
from correction_service.detector import AprilTagDetector

from correction_service.config import load_config


@pytest.mark.parametrize("tag_id", [0, 1])
@pytest.mark.parametrize("gap", [10, 12, 14])
def test_printed_outer_frame_preserves_tag_and_metric_corners(tag_id, gap):
    """复现现场额外黑框；旧 .05 筛选会丢失内部可解码候选。"""
    cfg = load_config(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    frame = np.full((1080, 1920), 255, np.uint8)
    # 120px 编码边长，外围白色间隔与8px装饰框均不属于公制边长。
    frame[312-gap:448+gap, 812-gap:948+gap] = 0
    frame[320-gap:440+gap, 820-gap:940+gap] = 255
    frame[320:440, 820:940] = draw(dictionary, tag_id, 120)
    tag = replace(cfg.tags[0], tag_id=tag_id)
    detector = AprilTagDetector(cfg.intrinsics, cfg.detection)
    batch = detector.detect(frame, {tag_id: tag})
    assert batch.marker_ids == (tag_id,)
    assert len(batch.detections) == 1
    assert np.allclose(batch.detections[0].corners,
                       [[409.5, 159.5], [469.5, 159.5],
                        [469.5, 219.5], [409.5, 219.5]], atol=1)
    assert batch.detections[0].reprojection_error_px < 1


def test_blank_frame_does_not_decode_with_two_configured_tags():
    """减少候选合并距离不应把纯背景识别为配置中的 Tag。"""
    cfg = load_config(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    tags = {i: replace(cfg.tags[0], tag_id=i) for i in (0, 1)}
    detector = AprilTagDetector(cfg.intrinsics, cfg.detection)
    assert detector.detect(np.full((1080, 1920), 180, np.uint8), tags).marker_ids == ()


@pytest.mark.parametrize("angle_deg", [0, 10, 17, 25])
@pytest.mark.parametrize("outer_frame", [False, True])
def test_small_tag_pose_with_independent_projected_truth(angle_deg, outer_frame):
    """9.9cm Tag在82cm距离：验证位置真值，不能仅以检测率证明精度。"""
    cfg = load_config(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    intrinsics = replace(cfg.intrinsics, distortion=np.zeros(5))
    tag = replace(cfg.tags[0], tag_id=1, size_m=0.099)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    paper = np.full((600, 600), 0 if outer_frame else 255, np.uint8)
    paper[40:560, 40:560] = 255
    paper[100:500, 100:500] = draw(dictionary, 1, 400)
    angle = np.radians(angle_deg)
    rotation = np.array([[np.cos(angle), np.sin(angle), 0],
                         [np.sin(angle), -np.cos(angle), 0], [0, 0, -1.]])
    rvec, _ = cv2.Rodrigues(rotation)
    translation = np.array([0.08, -0.12, 0.82])
    half = tag.size_m / 2
    points = np.array([[-half, half, 0], [half, half, 0],
                       [half, -half, 0], [-half, -half, 0]])
    pixels, _ = cv2.projectPoints(points, rvec, translation,
                                  intrinsics.camera_matrix, intrinsics.distortion)
    warp = cv2.getPerspectiveTransform(
        np.float32([[100, 100], [499, 100], [499, 499], [100, 499]]),
        pixels.reshape(4, 2).astype(np.float32),
    )
    frame = cv2.warpPerspective(paper, warp, (1920, 1080), borderValue=255)
    batch = AprilTagDetector(intrinsics, cfg.detection).detect(frame, {1: tag})
    assert batch.marker_ids == (1,)
    detected = batch.detections[0]
    expected_camera_position = -rotation.T @ translation
    pose = detected.camera_from_tag_standard
    camera_position = -pose[:3, :3].T @ pose[:3, 3]
    assert np.linalg.norm(camera_position[:2] - expected_camera_position[:2]) < 0.012
    assert np.max(np.linalg.norm(detected.corners - pixels.reshape(4, 2) * 0.5,
                                 axis=1)) < 0.8


def test_mixed_frame_solves_only_target_with_its_configured_size(monkeypatch):
    """真实解码0/1/9同帧，仅对目标1按其尺寸精修和求解PnP。"""
    cfg = load_config(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    frame = np.full((1080, 1920), 255, np.uint8)
    for tag_id, x in ((0, 400), (1, 800), (9, 1200)):
        frame[400:560, x:x + 160] = draw(dictionary, tag_id, 160)
    tag = replace(cfg.tags[1], size_m=0.245)
    detector = AprilTagDetector(cfg.intrinsics, cfg.detection)
    solve = detector._estimate_pose
    solved = []

    def record_pose(tag_id, corners, size_m):
        """记录真实PnP调用，确认其他ID未进入求解器。"""
        solved.append((tag_id, size_m))
        return solve(tag_id, corners, size_m)

    monkeypatch.setattr(detector, "_estimate_pose", record_pose)
    # 未指定目标时保留解码结果，不擅自选择一个 Tag 做 PnP。
    unselected = detector.detect(frame, {})
    assert set(unselected.marker_ids) == {0, 1, 9}
    assert unselected.detections == () and not solved
    batch = detector.detect(frame, {tag.tag_id: tag})
    assert set(batch.marker_ids) == {0, 1, 9}
    assert [item.tag_id for item in batch.detections] == [tag.tag_id]
    assert solved == [(tag.tag_id, tag.size_m)]
