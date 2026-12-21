"""Deterministic image-plane contracts. No ROS, camera, simulator or flight footage."""

import math

import cv2
import numpy as np
import pytest

from line_follow.detector import Detector, Track, overlay


def _tag(size, marker=1):
    aruco = cv2.aruco
    family = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    if hasattr(aruco, "generateImageMarker"):
        return aruco.generateImageMarker(family, marker, size)
    return aruco.drawMarker(family, marker, size)


@pytest.mark.parametrize("direction", [(0, -1), (0, 1), (-1, 0), (3, 4), (-4, 3)])
@pytest.mark.parametrize("width", [3, 13, 39])
def test_orientation_and_scale(direction, width):
    """At least three samples across thin stripes even on the fast path."""
    gray = np.full((480, 640), 180, np.uint8)
    axis = np.array(direction) / math.hypot(*direction)
    point = np.array((321, 239))
    start, end = [tuple(np.rint(point + d * axis).astype(int)) for d in (-170, 170)]
    cv2.line(gray, start, end, 25, width - 1, cv2.LINE_AA)
    detector = Detector(scale=.125)
    result = detector.detect(gray, 1204, direction=direction, width_px=width)
    assert result.stamp_ns == 1204 and result.valid and .45 <= result.quality <= 1
    assert result.width_px == pytest.approx(width, rel=.15)
    (segment,) = result.segments
    a, b = np.reshape(segment, (2, 2))
    assert (b - a) @ axis > 300
    assert abs(((a + b) / 2 - point) @ (-axis[1], axis[0])) < 1.


def test_tag_interruption_outside_predicted_region_recovers_in_same_frame():
    """Retain two observed spans. Never report the hidden line across the tag."""
    gray = np.full((720, 1280), 180, np.uint8)
    gray[40:285, 1000:1012] = 20
    gray[435:680, 1000:1012] = 20
    gray[300:420, 946:1066] = _tag(120)
    detector = Detector()
    failed = detector.detect(gray, 1, direction=(1, 0), width_px=12)
    assert not failed.valid
    hit = detector.detect(gray, 2, prediction=(500, 350), width_px=12)
    assert hit.valid and hit.used_roi and hit.fallback and len(hit.segments) == 2
    assert hit.support and all(y < 300 or y > 420 for _, y in hit.support)
    for x1, y1, x2, y2 in hit.segments:
        assert y2 < y1 < 300 or 420 < y2 < y1
        assert (x1 + x2) / 2 == pytest.approx(1005.5, abs=1)
    direct = detector.detect(gray, 3, prediction=(1000, 350), width_px=12)
    assert direct.valid and direct.used_roi and not direct.fallback
    output = overlay(gray, direct)
    assert output.shape == (720, 1280, 3) and gray[500, 1005] == 20


def test_geometry_receives_measured_centres_before_undistortion():
    """The displayed chord cannot substitute for the actual curved image samples."""
    gray = np.full((1200, 1920), 165, np.uint8)
    y = np.arange(1200)
    x = 550 + 16 * ((y - 600) / 600) ** 2
    cv2.polylines(gray, [np.column_stack((x, y)).astype(np.int32)], False, 35, 31, cv2.LINE_AA)
    result = Detector().detect(gray, 10, width_px=32)
    assert result.valid and len(result.support) <= 24
    u, v = np.array(result.support).T
    assert np.ptp(v) > 1000
    assert np.max(np.abs(u - (550 + 16 * ((v - 600) / 600) ** 2))) < 2.


def test_short_tape_and_ambiguous_parallel_lines():
    """Short, narrow tape at the edge is useful. Competing equal stripes are unsafe."""
    gray = np.full((480, 640), 165, np.uint8)
    gray[-65:, 90:100] = 30
    detector = Detector()
    assert detector.detect(gray, 5, width_px=10).valid
    gray[-65:, 200:210] = 30
    hit = detector.detect(gray, 6, width_px=10)
    assert not hit.valid and hit.reason == "ambiguous" and not hit.segments


@pytest.mark.parametrize("width_px", [None, 9])
def test_paper_edge_shadow_is_not_black_tape(width_px):
    """A crease against the white tag margin may have a plausible projected width."""
    gray = np.full((720, 1280), 130, np.uint8)
    gray[:, 450:] = 196
    gray[290:500, 446:455] = 80
    detector = Detector()
    assert not detector.detect(gray, 1, width_px=width_px).valid
    gray[290:500, 446:455] = 32
    gray[350:400, 446:455] = 80
    assert detector.detect(gray, 2, width_px=width_px).valid


def test_blank_interrupted_and_distractor_frames_are_distinct():
    """Repeated calls must not reuse detections or convert bright seams into tape."""
    gray = np.full((720, 1280), 170, np.uint8)
    detector = Detector()
    assert detector.detect(gray, 1).reason == "no_line"
    assert detector.detect(None, 2).reason == "image_missing"
    assert detector.detect(gray, 3, direction=(0, 0)).reason == "bad_prediction"
    assert detector.detect(gray, 4, width_px=math.nan).reason == "bad_prediction"
    gray[:, 200:203] = 40
    gray[:, 350:365] = 145
    gray[:, 500:510] = 230
    gray[300:450, 750:900] = _tag(150)
    assert not detector.detect(gray, 5, width_px=15).valid
    gray[:100, 500:610] = _tag(110, 123)[10:]
    shifted = cv2.warpAffine(gray, cv2.getRotationMatrix2D((640, 360), 15, 1),
                             (1280, 720), borderValue=170)
    angle = math.radians(15)
    assert not detector.detect(shifted, 6, direction=(math.sin(angle), math.cos(angle)),
                               width_px=11).valid


@pytest.mark.parametrize("angle", [0, 45, 78, 135])
def test_crossing_ruler_separates_without_previous_lock(angle):
    """The ruler and tape form one sparse contour. Neither the gap nor the arm is tape."""
    gray = np.full((540, 640), 167, np.uint8)
    center = np.array([320, 270])
    theta = math.radians(angle)
    axis = np.array([math.sin(theta), math.cos(theta)])
    normal = np.array([-axis[1], axis[0]])
    for delta, color, width in [(248 * axis, 20, 12), (130 * normal, 52, 18)]:
        a, b = [tuple(np.rint(center + sign * delta).astype(int)) for sign in (-1, 1)]
        cv2.line(gray, a, b, color, width, cv2.LINE_AA)
    result = Detector().detect(gray, 0, direction=tuple(axis), width_px=13)
    assert result.valid and not result.assisted and len(result.segments) == 2
    offsets = np.asarray(result.support) - center
    assert np.max(np.abs(offsets @ normal)) < 1.
    assert np.min(np.abs(offsets @ axis)) > 9.
    for span in result.segments:
        start, end = (np.reshape(span, (2, 2)) - center) @ axis
        assert start < end and start * end > 0


def test_profile_recovery_between_breaks_is_not_prediction_feedback():
    """Several individually short fragments compete with a stronger, off-track stripe."""
    gray = np.full((480, 640), 180, np.uint8)
    gray[120:360, 300:312] = 35
    detector = Detector()
    prior = Track()
    dt = 67_000_000
    for index in range(6):
        independent = detector.detect(gray, index * dt, width_px=12)
        prior = prior.observe(independent)
        if index == 0:
            assert 0 < prior.strength < .5 and prior.observe(independent) == prior
    assert prior.strength == 1.
    for i in range(150, 360, 35):
        gray[i:i + 5, 300:312] = 180
    gray[:, 345:357] = 25
    hints = dict(width_px=12, prediction=(305., 240.), track=prior)
    result = detector.detect(gray, 6 * dt, **hints)
    assert result.valid and result.assisted and len(result.segments) == 7
    assert all(abs(x - 305.5) < 1 and gray[round(y), round(x)] < 50 for x, y in result.support)
    assert prior.observe(result) == prior
    # The remaining evidence cannot fill a blank frame or prevent wide reacquisition.
    gray.fill(180)
    missing = detector.detect(gray, 7 * dt, **hints)
    assert not missing.valid and not missing.support and prior.observe(missing) == prior
    gray[50:430, 570:582] = 20
    found = detector.detect(gray, 8 * dt, **hints)
    assert found.valid and found.fallback and not found.assisted
    assert found.segments[0][0] == pytest.approx(575.5, abs=1)


@pytest.mark.parametrize("projected_width", [None, 14.])
def test_wrong_prior_over_a_wider_parallel_ruler_keeps_the_tape(projected_width):
    """A confident but displaced projection must not promote the wider steel leg."""
    gray = np.full((720, 960), 140, np.uint8)
    gray[:, 380:394] = 21
    gray[400:640, 433:453] = 54
    hit = Detector().detect(gray, 67_000_000, prediction=(442.5, 360.),
                            width_px=projected_width, track=Track(0, 1., 14.))
    assert hit.valid and not hit.assisted
    assert all(abs(x - 386.5) < 1 for x, _ in hit.support)


def test_close_rivals_and_stale_or_weak_priors_do_not_break_ties():
    """A unique close match may win only briefly without fresh independent evidence."""
    gray = np.full((480, 640), 185, np.uint8)
    gray[60:420, 300:312] = 22
    gray[60:420, 348:360] = 30
    detector = Detector()
    prior = Track(0, 1., 12.)
    hints = dict(width_px=12, prediction=(305.5, 240.))
    assert detector.detect(gray, 60_000_000, track=Track(0, .35, 12.), **hints).reason == "ambiguous"
    hit = detector.detect(gray, 60_000_000, track=prior, **hints)
    assert hit.valid and hit.assisted and hit.segments[0][0] == pytest.approx(305.5, abs=1.)
    assert prior.observe(hit).at(120_000_000) < prior.at(60_000_000)
    assert detector.detect(gray, 400_000_000, track=prior, **hints).reason == "ambiguous"
    gray[:, 348:360] = 185
    gray[60:420, 324:336] = 30
    assert detector.detect(gray, 120_000_000, track=prior, **hints).reason == "ambiguous"


def test_even_strong_history_cannot_manufacture_tape_from_a_tag_or_shadow():
    detector = Detector()
    hints = dict(width_px=15, prediction=(307., 240.), track=Track(0, 1., 15.))
    for level, width in [(80, 15), (20, 4), (20, 32)]:
        gray = np.full((480, 640), 130, np.uint8)
        gray[:, 307 - width // 2:307 + (width + 1) // 2] = level
        assert not detector.detect(gray, 60_000_000, **hints).valid
    gray.fill(170)
    gray[180:300, 300:420] = _tag(120)
    assert not detector.detect(gray, 60_000_000, **hints).valid
