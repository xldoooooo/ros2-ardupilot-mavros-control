"""印刷外框与多 Tag 画面的检测回归；角点与目标尺寸必须保持正确。"""

from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest
from correction_service.detector import AprilTagDetector

from correction_service.config import load_config
from correction_service.geometry import compute_planar_correction
from correction_service.sampling import RejectedSample, SamplingRun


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


@pytest.mark.parametrize("right_shift", [0, 1])
def test_separated_copies_cannot_choose_a_keyframe_by_detection_order(right_shift):
    """K5 合成内参，复制同一张纸。右码移动一像素不得决定整个停留段的中心。"""
    cfg = load_config(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    # 略带桶形畸变，避免理想正视方形的 IPPE 退化。
    intrinsics = replace(cfg.intrinsics, height=1200, distortion=np.array([-.01, 0., 0., 0., 0.]),
                         camera_matrix=np.array([[1150., 0., 960.], [0., 1150., 600.], [0., 0., 1.]]))
    tag = replace(cfg.tags[1], size_m=.15)
    detector = AprilTagDetector(intrinsics, replace(cfg.detection, roi_enabled=True))
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    paper = np.rot90(draw(dictionary, tag.tag_id, 120), 2)
    frame = np.full((1200, 1920), 255, np.uint8)
    frame[540:660, 650:770] = paper
    frame[538+right_shift:658+right_shift, 1150:1270] = paper
    run = SamplingRun(tag.tag_id, cfg.quality, cfg.keyframe)
    raw = np.eye(4)
    raw[0, 3] = 5.
    accepted = 0
    for index in range(24):
        stamp = 100_000_000_000 + index * 100_000_000
        batch = detector.detect(frame, {tag.tag_id: tag})
        assert batch.marker_ids == (1, 1) and len(batch.detections) == 2
        assert run.record_processing(stamp, batch.processing_time_ms, age_ns=0, max_age_ms=20.) is None
        run.processed(len(batch.marker_ids))
        selected = run.target(batch)
        if isinstance(selected, RejectedSample):
            assert "同一" in selected.reason
            continue
        correction = compute_planar_correction(
            selected.camera_from_tag_standard, tag, cfg.t_fcu_camera, raw,
        )
        assert selected.reprojection_error_px <= cfg.detection.max_reprojection_error_px
        assert np.degrees(correction.tilt_rad) <= cfg.detection.max_correction_tilt_deg
        _, quality = run.measure(
            correction, stamp_ns=stamp, reprojection_px=selected.reprojection_error_px,
            delta_ms=0., time_source="header", processing_ms=batch.processing_time_ms,
            velocity=(0., 0., 0.),
        )
        run.publish_quality(quality)
        accepted += 1
    progress = run.snapshot()
    print("K5", right_shift, progress.detections_total, accepted, progress.quality.converged,
          progress.quality.odin_tag_y_m)
    assert progress.detections_total == 48 and accepted == 0
    assert not progress.quality.converged
    assert isinstance(run.target(replace(batch, detections=batch.detections[::-1])), RejectedSample)
    # 重码不能把下一次搜索区域锁在任意一个解上。
    frame[:, :900] = 255
    recovered = detector.detect(frame, {1: tag})
    assert not recovered.roi_used and recovered.marker_ids == (1,)
    assert run.target(recovered) is recovered.detections[0]


def test_one_pnp_solution_cannot_disambiguate_two_distinct_prints(monkeypatch):
    """同一轮廓的重复解码仍按原顺序选解。分离的解码即使只剩一个 PnP 也不采纳。"""
    cfg = load_config(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    detector = AprilTagDetector(cfg.intrinsics, cfg.detection)
    run = SamplingRun(1, cfg.quality, cfg.keyframe)
    left = np.float32([[300, 200], [360, 200], [360, 260], [300, 260]])
    right = left + [250, 0]
    solve = detector._estimate_pose

    def solve_left(marker_id, corners, size_m):
        """模拟右侧目标解算失败，保留其成功解码的角点。"""
        return None if corners is right else solve(marker_id, corners, size_m)

    monkeypatch.setattr(detector, "_estimate_pose", solve_left)
    same = detector._batch((1, 1), (left, left), cfg.tags, 0.)
    assert len(same.detections) == 2 and run.target(same) is same.detections[0]
    for corners in ((left, right), (right, left)):
        separated = detector._batch((1, 1), corners, cfg.tags, 0.)
        assert len(separated.detections) == 1
        assert isinstance(run.target(separated), RejectedSample)
