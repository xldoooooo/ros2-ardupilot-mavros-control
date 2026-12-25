"""Offline camera checks with project prints, known PnP inputs and synthetic frame lag."""

import json

import cv2 as cv
import numpy as np
import pytest

from visual_simulation.camera import (
    Projection,
    Renderer,
    camera_transform,
    image_camera,
    load_camera,
)
from visual_simulation.scene import load_scene, tag_corners
from visual_simulation.ue.optics import _fcu, evaluate


def _states(folder, poses):
    path = folder / "flight.jsonl"
    rows = [{"frame": i, "t": i / 60, "pose": p} for i, p in poses.items()]
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    return path


def test_pnp_inverts_rotated_camera_and_lever_arm():
    lens = image_camera(load_camera(), {"rectify": True, "residual_px": 0})
    tag = load_scene("strawberry_fuyang")["configured_tags"][2]
    pose = [20.41, 0.03, 1.5, 0.07, -0.15, 1.1]
    measured = Projection(pose, lens, 0).project(tag_corners(tag))
    axes, position = _fcu(measured, tag, lens)
    expected, _ = camera_transform(pose, np.eye(4))
    np.testing.assert_allclose(axes, expected, atol=1e-7)
    np.testing.assert_allclose(position, pose[:3], atol=1e-7)


def test_pose_mismatch_and_missed_tag_zero_are_visible(tmp_path):
    lens = image_camera(load_camera(), {"rectify": True, "residual_px": 0})
    renderer = Renderer("strawberry_fuyang", lens)
    pose = [-0.1, 0, 1.25, 0, 0, np.pi / 2]
    image = renderer.render(pose)
    # Keep the observed image unchanged but move the scorer's reference by 5 cm.
    shifted = [-0.05, *pose[1:]]
    path = _states(tmp_path, {0: pose, 1: shifted, 2: pose, 3: [6, 0, 1, 0, 0, 0]})
    for i in range(4):
        assert cv.imwrite(str(tmp_path / f"down_{i:06d}.png"), image if i < 2 else np.zeros_like(image))
    result = evaluate(path, tmp_path)["down"]["native"]
    assert (result["full"], result["detected"]) == (3, 2)
    assert result["detection_rate"] == pytest.approx(2 / 3)
    assert result["position_error_mm"]["samples"] == 2
    first, moved, missed, absent = result["rows"]
    assert first["ids"] == [0]
    assert max(first["tags"][0]["corner_error_px"]) < 1
    assert first["tags"][0]["measured_px"] == moved["tags"][0]["measured_px"]
    assert moved["tags"][0]["position_error_mm"] == pytest.approx(50, abs=first["tags"][0]["position_error_mm"])
    assert "measured_px" not in missed["tags"][0] and not absent["tags"]


def test_history_uses_paired_source_interval_and_skips_static_images(tmp_path):
    rebuilt = tmp_path / "tsr"
    rebuilt.mkdir()
    states = _states(tmp_path, {i: [0] * 6 for i in (8, 10, 16, 18, 20)})
    first = np.full((1080, 1920), 40, "u1")
    first[:, :250] = 160
    second = np.roll(first, 160, axis=1)
    # Add a constant exposure bias as well as a known quarter-frame mixture.
    mixture = cv.addWeighted(second, 0.75, first, 0.25, 7)
    for i in (8, 10, 16, 18, 20):
        name = f"gimbal_{i:06d}.png"
        assert cv.imwrite(str(tmp_path / name), first if i == 8 else second)
        if i != 20:
            assert cv.imwrite(str(rebuilt / name), first if i == 8 else mixture)
    result = evaluate(states, tmp_path, rebuilt, step=2)
    paired = result["gimbal"]["paired"]
    assert paired["native_only"] == [20] and paired["frames"] == 4
    assert paired["history_fraction"]["samples"] == 1
    assert paired["history_fraction"]["median"] == pytest.approx(0.25)
    assert result["down"]["native"]["detection_rate"] is None
    assert result["down"]["paired"]["history_fraction"] is None


def test_missing_pose_and_resized_camera_cannot_be_scored(tmp_path):
    path = _states(tmp_path, {1: [0] * 6})
    image = tmp_path / "down_000002.png"
    assert cv.imwrite(str(image), np.zeros((120, 192), "u1"))
    with pytest.raises(ValueError, match="缺少同号"):
        evaluate(path, tmp_path)
    image.rename(tmp_path / "down_000001.png")
    with pytest.raises(ValueError, match="1920×1200"):
        evaluate(path, tmp_path)
