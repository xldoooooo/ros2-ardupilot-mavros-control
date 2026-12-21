"""Known-ray geometry, print orientation and original-resolution sensor regression."""

import json
import math

import cv2
import numpy as np
import pytest

from visual_simulation.camera import (
    Projection,
    Renderer,
    camera_transform,
    image_camera,
    load_camera,
    validate_effects,
)
from visual_simulation.scene import load_scene


def test_level_translation_roll_pitch_yaw_and_ground_height():
    """Check projections against right triangles, independently of matrix code."""
    lens = load_camera("standard")
    target = [[0, 0, 1]]
    angle = math.atan(0.25)
    cases = [
        ([0, 0, 3, 0, 0, 0], [0, 0]),
        ([0.1, 0.2, 3, 0, 0, 0], [64, 32]),
        ([0.1, 0.2, 2, 0, 0, 0], [128, 64]),
        ([-0.1, 0, 3, 0, 0, math.pi / 2], [32, 0]),
        ([0, 0, 3, angle, 0, 0], [160, 0]),
        ([0, 0, 3, 0, angle, 0], [0, -160]),
    ]
    for pose, expected in cases:
        pixel = Projection(pose, lens, 1).project(target)[0]
        assert np.allclose(pixel - [319.5, 239.5], expected, atol=1e-9)
    footprint = Renderer({"ground_z": 1}, lens).annotations(cases[0][0])["footprint"]
    assert np.allclose(footprint, [[0.75, 1], [0.75, -1], [-0.75, -1], [-0.75, 1]])


def test_refresh_lever_and_five_distortion_coefficients():
    """Expand the distortion polynomial independently. A yaw rotates the mount once."""
    lens = load_camera("refresh")
    _, center = camera_transform([2, 1, 1.515, 0, 0, math.pi / 2], lens["T_fcu_camera"])
    assert np.allclose(center, [2, 1.107, 1.5])
    # Nominal optical rays have x right (south), y down (west), depth 1.5 m.
    projection = Projection([0, 0, 1.515, 0, 0, 0], lens, 0)
    x, y = 0.18, -0.10
    r2 = x*x + y*y
    scale = 1 - 0.5477167652984403*r2 + 0.4090910337589189*r2**2 - 0.273873050870248*r2**3
    p1, p2 = 0.00045505143305834856, 0.0016883956791355055
    u = x * scale + 2*p1*x*y + p2*(r2 + 2*x*x)
    v = y * scale + 2*p2*x*y + p1*(r2 + 2*y*y)
    expected = [948.3535790818033 + 2259.150232686555*u,
                596.3627214345703 + 2259.4920794374293*v]
    assert np.allclose(projection.project([[0.257, -0.27, 0]])[0], expected, rtol=0, atol=1e-8)
    # Far from the optical axis the polynomial extrapolates back into the
    # image. Only actual ground intersections are in the labels.
    renderer = Renderer("standard", lens)
    assert not renderer.annotations([1, 0, 1.5, 0, 0, 0])["tags"]


@pytest.mark.parametrize("count", [4, 5, 8])
def test_corner_residual_preserves_lens_and_does_not_amplify(count):
    lens = load_camera("refresh")
    lens["D"] = (lens["D"] + [0.03, -0.01, 0.004])[:count]
    k = np.array(lens["K"])
    x, y = lens["width"] - 1, lens["height"] - 1
    pixels = np.array([[0, 0], [x, 0], [x, y], [0, y], [400, 300]], float)
    rays = cv2.undistortPoints(pixels, k, None).reshape(-1, 2)
    xyz = np.column_stack([rays, np.ones(len(rays))])

    def offsets(camera):
        projected = cv2.projectPoints(xyz, np.zeros(3), np.zeros(3), k, np.array(camera["D"]))[0]
        return projected.reshape(-1, 2) - pixels

    raw = offsets(lens)
    view = image_camera(lens, {"rectify": True, "residual_px": .25})
    displacement = offsets(view)
    assert np.linalg.norm(displacement[:4], axis=1).max() == pytest.approx(.25)
    assert np.allclose(displacement, raw * (.25 / np.linalg.norm(raw[:4], axis=1).max()))
    assert view["K"] == lens["K"] and view["T_fcu_camera"] == lens["T_fcu_camera"]
    assert image_camera(lens, {"rectify": False})["D"] == lens["D"]
    assert image_camera(lens, {"rectify": True, "residual_px": 0})["D"] == [0.] * count
    assert np.allclose(offsets(image_camera(lens, {"rectify": True, "residual_px": 5000})), raw)
    assert image_camera("standard", {"rectify": True, "residual_px": .25})["residual_px"] == 0


def test_official_tag_zero_bits_and_order():
    """Sample the official print, not an expected image from the OpenCV dictionary."""
    renderer = Renderer("tags", "standard")
    pose = [0, 0, 1.5, 0, 0, 0]
    image = renderer.render(pose)
    # AprilRobotics Tag 0 data bits also verified independently in the project
    # correction orientation regression. Here each cell spans eight pixels.
    observed = image[212:276:8, 292:356:8, 0] > 127
    rows = ["00000000", "01101010", "00111010", "00110000",
            "01010000", "00101100", "00001000", "00000000"]
    assert np.array_equal(observed, [[bit == "1" for bit in row] for row in rows])
    label = renderer.annotations(pose)["tags"][0]
    assert np.allclose(label["corners"], [[287.5, 207.5], [351.5, 207.5],
                                          [351.5, 271.5], [287.5, 271.5]])
    assert np.allclose(label["axes"][:3], [[319.5, 239.5], [319.5, 207.5], [287.5, 239.5]])


def test_partial_print_near_ground_does_not_fold_far_corners_into_image():
    """At 155 mm optical height only the edge nearest the FCU is in view."""
    renderer = Renderer("standard", "refresh")
    pose = [-0.22, 0, 0.17, 0, 0, 0]
    labels = renderer.annotations(pose)
    tag, = labels["tags"]
    assert not tag["in_frame"] and not tag["corners"] and not tag["axes"]
    assert [corner["index"] for corner in tag["visible_corners"]] == [2, 3]
    # The actual visible bottom edge lands at opposite image margins.
    right, left = (corner["pixel"] for corner in tag["visible_corners"])
    assert right[0] > 1800 and left[0] < 100
    json.dumps(labels, allow_nan=False)
    assert renderer.render(pose).shape == (1200, 1920, 3)


@pytest.mark.parametrize("z", [1.0, 1.5, 2.0, 20.0])
def test_tape_pixel_area_scales_with_focal_length_and_altitude(z):
    camera = load_camera("standard")
    scene = load_scene("broken")
    for fx in (640, 480):
        camera["K"][0][0] = fx
        frame = Renderer(scene, camera).render([0.8, 0, z, 0, 0, 0])
        # Coverage integrates gray edge pixels, including widths below one px.
        width_px = ((218 - frame[240, :, 0].astype(float)) / (218 - 12)).sum()
        # 8x coverage grid plus 8-bit quantization.
        assert width_px == pytest.approx(0.015 * fx / z, abs=1/8 + 2/206)


def test_motion_blur_noise_and_jpeg_are_seeded_and_do_not_change_labels():
    renderer = Renderer("standard", "standard")
    pose = [0, 0, 1.5, 0, 0, 0]
    effects = {"noise_std": 5, "brightness": 0.85, "blur_px": 7,
               "blur_deg": -30, "jpeg_quality": 74}
    original = renderer.annotations(pose)
    data = renderer.jpeg(pose, effects=effects, seed=20)
    assert renderer.jpeg(pose, effects=effects, seed=20) == data
    assert renderer.jpeg(pose, effects=effects, seed=21) != data
    encoded = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    assert np.array_equal(encoded, renderer.render(pose, effects=effects, seed=20))
    assert renderer.annotations(pose) == original
    with pytest.raises(ValueError):
        validate_effects({"jpeg_quality": -1})
    with pytest.raises(ValueError):
        validate_effects({"unknown_effect": 1})


def test_mount_error_and_clipped_frustum_are_explicit():
    camera = load_camera("standard")
    camera["T_fcu_camera"][0][1] = 1
    with pytest.raises(ValueError, match="刚体"):
        load_camera(camera)
    renderer = Renderer("standard", "standard")
    nadir = renderer.annotations([0, 0, 1.5, 0, 0, 0])
    horizon = renderer.annotations([0, 0, 1.5, 0, math.pi / 2, 0])
    upward = renderer.annotations([0, 0, 1.5, math.pi, 0, 0])
    assert not nadir["footprint_clipped"] and horizon["footprint_clipped"]
    assert not upward["valid"] and not upward["footprint"]
    json.dumps(horizon, allow_nan=False)
