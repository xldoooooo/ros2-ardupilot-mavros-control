"""Deterministic down-camera geometry, timing, and controller-acknowledged history."""

import json
import math

import cv2
import numpy as np
import pytest

from line_follow.detector import Detection, Detector
from line_follow.geometry import Estimator
from tests.support.line_geometry import K, MOUNT, SHAPE, state

# Synthetic capture clock in nanoseconds.
T0 = 1_000_000_000
DT = 80_000_000


def observe(estimator, t, *, u=330., slope=0., length=600., width=15., assisted=False, **values):
    """Draw a symmetric segment in original pixels for a level FCU."""
    estimator.push(state(t, **values))
    hints = estimator.predict(t, SHAPE)
    a = length / 2
    segment = (u + a * slope, 500 + a, u - a * slope, 500 - a)
    g, reason = estimator.update(Detection(t, True, .85, "observed", (segment,), width,
                                          assisted=assisted))
    return hints, g, reason


@pytest.mark.parametrize("angle", [-5., 5.])
def test_actual_travel_unlocks_continuous_correction_and_survives_reversal(angle):
    estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    slope = math.tan(math.radians(angle))
    seed = None
    for i in range(161):
        x = .075 * i
        _, g, reason = observe(estimator, T0 + i * DT, u=500. - 100. * slope, slope=slope,
                               raw=[x, x * slope, 1.025], goal=[13., 0.], seed=seed)
        if i:
            assert g, reason
            seed = g
            if x < 1.2:
                assert "anchor" not in g
    assert seed["point"][1] == pytest.approx(12.1 * slope)
    assert seed["anchor"]["point"][1] == pytest.approx(12. * slope, abs=.015)
    for i in (161, 162):
        _, g, reason = observe(estimator, T0 + i * DT, u=500. - 100. * slope, slope=slope,
                               raw=[12., 12. * slope, 1.025], start=[13., 0.], goal=[0., 0.],
                               seed=seed, segment=3, generation=8)
    assert g["anchor"] == seed["anchor"]
    assert g["direction"][0] < 0.


@pytest.mark.parametrize("mode", ["hover", "assisted", "short", "steep", "fast", "unacknowledged"])
def test_only_slow_independent_spatial_evidence_can_expand_the_envelope(mode):
    estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    seed = None
    slope = .16 if mode == "steep" else .09
    for i in range(32):
        x = 0. if mode == "hover" else .08 * i
        t = T0 + i * (DT // 2 if mode == "fast" else DT)
        _, g, _ = observe(estimator, t, u=500. - 100. * slope, slope=slope, seed=seed,
                          raw=[x, x * slope, 1.025], assisted=mode == "assisted",
                          length=100. if mode == "short" else 600.)
        if g:
            assert "anchor" not in g
            if mode != "unacknowledged":
                seed = g
    assert g


@pytest.mark.parametrize("retarget", [False, True])
def test_length_change_keeps_the_same_votes_for_both_ack_schedules(retarget):
    """A millimetre of extra length changes neither station coordinates nor learned evidence."""
    runs = []
    for separate in (False, True):
        estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
        seed = None
        accepted = []
        for i in range(41):
            stamp = T0 + i * DT
            moving = retarget and (i // 6) % 2
            leg = dict(goal=[8.001 if moving else 8., 0.], raw=[.08 * i, 0., 1.025])
            _, proposal, reason = observe(estimator, stamp, seed=seed, **leg)
            if i:
                assert proposal, reason
                accepted.append(proposal)
                seed = proposal
                if separate:
                    # A repeated raw pose can carry a newer ACK before the next image.
                    estimator.push(state(stamp, now_ns=stamp + 10_000_000, seed=seed, **leg))
        runs.append(accepted)
    anchors = [sum("anchor" in g for g in run) for run in runs]
    assert anchors == [25, 25]
    assert runs[0] == runs[1]


@pytest.mark.parametrize("change", [
    {"goal": [8., .12]}, {"start": [0., .05], "goal": [8., .05]},
    {"start": [8., 0.], "goal": [0., 0.]}, {"revision": 1, "generation": 8},
])
def test_old_ack_cannot_restore_votes_after_a_basis_change(change):
    """Reproject only the accepted raw seed, never old stations or in-flight pixels."""
    estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    seed = None
    for i in range(16):
        _, seed, _ = observe(estimator, T0 + i * DT, raw=[.08 * i, 0., 1.025], seed=seed)
    assert "anchor" not in seed and len(estimator._votes) == 14
    # Retarget while a newer image and the preceding proposal await completion.
    stamp = T0 + 16 * DT
    estimator.push(state(stamp, seed=estimator._history, raw=[1.28, 0., 1.025]))
    estimator.predict(stamp, SHAPE)
    estimator.push(state(stamp, seed=seed, raw=[1.28, 0., 1.025], **change))
    assert estimator._history == seed
    assert not estimator._pending and not estimator._votes
    assert estimator.update(Detection(stamp, True, .9, "observed"))[0] is None
    for i in (17, 18):
        _, proposal, _ = observe(estimator, T0 + i * DT, seed=seed,
                                 raw=[.08 * i, 0., 1.025], **change)
    assert proposal and "anchor" not in proposal


@pytest.mark.parametrize("shift", [-1.e-9, 0., 1.e-9])
@pytest.mark.parametrize("origin", [.075, .5, .525])
def test_vote_spacing_and_backtracking_at_exactly_one_bin(origin, shift):
    """Direct and accumulated motion must agree at 75 mm and the last 1.2 m exposure."""
    step = .075 + shift
    for integrated in (False, True):
        estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
        seed = None
        x = origin - step
        for i in range(18):
            if i:
                x = x + step if integrated else origin + (i - 1) * step
            stamp = T0 + i * DT
            _, seed, reason = observe(estimator, stamp, u=500., raw=[x, 0., 1.025], seed=seed)
            if i:
                assert seed, reason
                assert ("anchor" in seed) == (i == 17 and shift >= 0.)
        count = len(estimator._pending[stamp].votes)
        assert count == (17 if shift >= 0. else 9)
        # Exactly one bin back is allowed. Only a larger reverse step resets the evidence.
        x = x - step if integrated else origin + 15 * step
        observe(estimator, stamp + DT, u=500., raw=[x, 0., 1.025], seed=seed)
        assert len(estimator._pending[stamp + DT].votes) == (1 if shift > 0. else count)


def test_slow_travel_accumulates_but_a_camera_gap_does_not_supply_progress():
    estimator = Estimator(K, np.zeros(5), MOUNT)
    for i in range(150):
        _, g, _ = observe(estimator, T0 + i * DT, raw=[i * .01, 0., 1.025])
    assert "anchor" in g  # More than 350 ms per bin, with fresh independent observations.
    old = g["anchor"]
    for i in range(2):
        _, g, _ = observe(estimator, T0 + (200 + i) * DT, raw=[3., 0., 1.025])
    assert g["anchor"] == old


@pytest.mark.parametrize("initial", [10, 40])
def test_independent_main_line_recovers_after_wrong_initial_lock(initial):
    """A lone sustained challenger can displace a false lock. A short one cannot."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    switched = False
    for i in range(initial + 55):
        _, g, reason = observe(estimator, T0 + i * DT, raw=[.08 * i, 0., 1.025],
                               u=350. if i < initial else 500.)
        if i == initial - 1:
            assert g["point"][1] == pytest.approx(.15)
            assert ("anchor" in g) == (initial == 40)
        if initial <= i < initial + 5:
            assert g is None
        if reason == "重新确认直线":
            switched = True
            assert "anchor" not in g
            assert g["point"][1] == pytest.approx(0.)
    assert switched and "anchor" in g
    assert g["point"][1] == pytest.approx(0.)
    # Return of the distractor must not pull the now-established main line away.
    for j in range(1, 35):
        _, g, _ = observe(estimator, T0 + (i + j) * DT, raw=[.08 * (i + j), 0., 1.025], u=350.)
        assert g is None
        if j < 30:
            assert not estimator.unresolved
    assert estimator.unresolved
    observe(estimator, T0 + (i + 35) * DT, raw=[.08 * (i + 35), 0., 1.025], u=500.)
    assert not estimator.unresolved


def test_real_detector_split_stripe_and_raw_geometry_serialization():
    """The detector can see both sides of an interruption without filling it in."""
    im = np.full(SHAPE, 210, np.uint8)
    im[10:380, 323:338] = 25
    im[620:960, 323:338] = 25
    estimator = Estimator(K, np.zeros(5), MOUNT)
    detector = Detector()
    for i in range(3):
        stamp = T0 + i * DT
        estimator.push(state(stamp))
        hints = estimator.predict(stamp, im.shape)
        assert hints["width_px"] == pytest.approx(15)
        assert hints["direction"] == pytest.approx([0, -1], abs=.001)
        detection = detector.detect(im, stamp, **hints)
        assert detection.valid and len(detection.segments) == 2
        geometry, _ = estimator.update(detection)
        if i == 0:
            assert geometry is None
            continue
        g = json.loads(json.dumps(geometry, allow_nan=False))
        assert g["stamp_ns"] == stamp
        assert g["point"][1] + .03 == pytest.approx(.20, abs=.001)
        assert g["direction"] == pytest.approx([1., 0.], abs=.001)
        assert g["span"] > .85 and g["direction_quality"] >= .5
        assert g["position_quality"] >= .5


def test_distorted_oblique_view_uses_the_interpolated_pose_and_height():
    """Independently project a known ground segment at two different camera heights."""
    d = np.array((-.22, .07, .001, -.003, .01))
    estimator = Estimator(K, d, MOUNT)
    axis = np.array((.07, -.13, .65))
    angle = np.linalg.norm(axis)
    axis /= angle
    rotation = cv2.Rodrigues(axis * angle)[0]
    points = np.array(((.12, .15, .01), (.72, .21, .01)))
    for i, z in enumerate((1.12, 1.32)):
        t = T0 + i * DT
        raw = np.array((.3, .05, z))
        for sign in (-1, 1):
            half = (angle + .02 * sign) / 2
            # Equivalent opposite quaternion signs straddle the capture.
            q = sign * np.r_[axis * math.sin(half), math.cos(half)]
            estimator.push(state(t + sign * 10_000_000, xyzw=q,
                                 raw=raw + sign * np.array((.01, .02, .03))))
        camera = raw + rotation @ MOUNT[:3, 3]
        optical = (rotation @ MOUNT[:3, :3]).T
        uv = cv2.projectPoints(points, cv2.Rodrigues(optical)[0], -optical @ camera, K, d)[0]
        hints = estimator.predict(t, SHAPE)
        # Deliberately reverse endpoint ordering.
        detection = Detection(t, True, .90, "observed", (tuple(uv[::-1].ravel()),),
                              hints["width_px"])
        g, _ = estimator.update(detection)
    assert g["observed_at"] == pytest.approx([.3, .05])
    assert g["point"] == pytest.approx([.42, .18], abs=1e-7)
    assert g["direction"] == pytest.approx(np.array([1., .1]) / math.hypot(1, .1))
    assert g["stamp_ns"] == t and hints["width_px"] < 13


@pytest.mark.parametrize("width", [.015, .025, .048])
def test_curved_image_stripe_uses_measured_centers_before_fitting(width):
    """Fitting a straight chord first used to bias both projected endpoints by 6 mm."""
    k = np.array(((1100., 0., 480.), (0., 1100., 300.), (0., 0., 1.)))
    d = np.array((-.55, .41, .0005, .0017, -.27))
    camera = np.array((.1, 0., 1.01))
    rotation = MOUNT[:3, :3].T
    stripe = np.column_stack((np.linspace(-.24, .44, 90), np.full(90, .20), np.full(90, .01)))
    edges = np.vstack((stripe + [0., width / 2, 0.], stripe[::-1] - [0., width / 2, 0.]))
    px = cv2.projectPoints(edges, cv2.Rodrigues(rotation)[0], -rotation @ camera, k, d)[0]
    image = np.full((600, 960), 195, np.uint8)
    cv2.fillPoly(image, [np.rint(px).astype(np.int32)], 22, cv2.LINE_AA)
    estimator = Estimator(k, d, MOUNT, tape_width_m=width)
    detector = Detector()
    for t in (T0, T0 + DT):
        estimator.push(state(t))
        detection = detector.detect(image, t, **estimator.predict(t, image.shape))
        assert detection.valid and detection.support
        geometry, _ = estimator.update(detection)
    # One distorted sensor pixel at this range is approximately one millimetre.
    assert geometry["point"][1] == pytest.approx(.20, abs=.001)


@pytest.mark.parametrize("yaw", (-.18, 0., .18))
def test_tag_revision_reversal_and_missing_line_keep_the_same_raw_evidence(yaw):
    """Preserve raw evidence across calibration. The new pose uses Rz + t once."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    slope = -math.tan(yaw)
    for i in (0, 1):
        _, g, _ = observe(estimator, T0 + i * DT, slope=slope)
    old_point = np.array(g["point"])
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array(((c, -s), (s, c)))
    # Reverse, with an arbitrary new longitudinal origin and 5 cm remaining offset.
    new = {
        "generation": 8, "revision": 1, "segment": 3, "start": [8., 0.], "goal": [0., 0.],
        "seed": g, "corrected": True, "yaw": yaw, "translation": [2.3, .05 - (rotation @ old_point)[1]],
    }
    gap = T0 + 12_000_000_000
    estimator.push(state(gap, **new))
    hints = estimator.predict(gap, SHAPE)
    assert hints["direction"] == pytest.approx([s * -1, c])
    assert estimator.update(Detection(gap, False, 0., "no_line")) == (None, "no_line")
    for i in (1, 2, 3):
        _, current, _ = observe(estimator, gap + i * DT, slope=slope, length=80, **new)
        if i == 1:
            assert current is None
            continue
        assert current["point"] == pytest.approx(old_point)
        assert (rotation @ current["point"] + new["translation"])[1] == pytest.approx(.05)
        assert rotation @ current["direction"] == pytest.approx([-1., 0.])
        assert current["direction_quality"] >= .5


def test_prior_free_cue_inverts_the_actual_transform_and_uses_current_waypoints():
    estimator = Estimator(K, np.zeros(5), MOUNT)
    # A task +X leg under a +90 degree correction corresponds to raw -Y.
    corrected = {
        "corrected": True, "revision": 1, "yaw": math.pi / 2, "translation": [5., -2.1],
        "start": [5., -2.], "goal": [9., -2.], "origin": [.8, -.7, .06],
    }
    for i in (0, 1):
        t = T0 + i * DT
        estimator.push(state(t, **corrected))
        assert estimator.predict(t, SHAPE)["direction"] == pytest.approx([1., 0.])
        g, _ = estimator.update(Detection(t, True, .9, "observed", ((200, 500, 800, 500),), 15))
    assert g["point"] == pytest.approx([.1, 0.])
    assert g["direction"] == pytest.approx([0., -1.])
    # Retargeting a map route may update local endpoints within one epoch.
    estimator.push(state(T0 + 2 * DT, generation=9))
    assert estimator.predict(T0 + 2 * DT, SHAPE)["direction"] == pytest.approx([0., -1.])
    estimator.push(state(T0 + 3 * DT, generation=9, goal=[0., 8.]))
    assert estimator.predict(T0 + 3 * DT, SHAPE)["direction"] == pytest.approx([-1., 0.])


def test_out_of_fov_projection_does_not_create_a_false_roi():
    """An extrapolated polynomial can map a remote point back inside the image."""
    estimator = Estimator(K, [-.50, 0., 0., 0., 0.], MOUNT)
    for i in (0, 1):
        _, g, _ = observe(estimator, T0 + i * DT)
    # A normalized radius of 1.4 folds almost onto the optical center.
    estimator.push(state(T0 + 2 * DT, raw=[0., g["point"][1] - 1.4, 1.025]))
    hints = estimator.predict(T0 + 2 * DT, SHAPE)
    assert hints["prediction"] is None
    assert hints["width_px"] == pytest.approx(15., abs=.01)


def test_short_strip_support_is_spatial_and_reacquisition_rejects_a_seam():
    estimator = Estimator(K, np.zeros(5), MOUNT)
    for i in range(18):
        _, g, _ = observe(estimator, T0 + i * DT, length=80, slope=.12)
    assert g["position_quality"] >= .5 and g["direction_quality"] < .5
    assert g["direction"] == pytest.approx([1., 0.])
    for i in range(1, 11):
        # The local strip bends. Historically the center follows slope 0.04.
        x = i / 10
        _, g, _ = observe(estimator, T0 + (17 + i) * DT, length=80, slope=(-1)**i * .08,
                          raw=[x, 0., 1.025], u=330 - 40 * x)
    assert g["span"] > .9 and g["direction_quality"] >= .5
    assert g["direction"][1] == pytest.approx(.04, abs=.01)
    # Travel more than a metre without observations. Move across the line
    # and back; the predicted pixel must move with the raw pose.
    t = T0 + 28 * DT
    predictions = []
    for i, y in enumerate((0., .1, 0.)):
        stamp = t + i * DT
        estimator.push(state(stamp, raw=[2.2, y, 1.025]))
        predictions.append(estimator.predict(stamp, SHAPE)["prediction"][0])
        assert estimator.update(Detection(stamp, False, 0., "no_line"))[0] is None
    assert predictions[0] == pytest.approx(predictions[2])
    assert predictions[1] - predictions[0] == pytest.approx(100., abs=1.)
    for i, (u, width) in enumerate(((242., 5.), (430., 15.), (242., 15.), (242., 15.))):
        _, result, reason = observe(estimator, t + (i + 3) * DT, u=u, width=width, length=90,
                                    slope=.04, raw=[2.2, 0., 1.025])
        if i < 3:
            assert result is None
        else:
            assert result["point"][1] == pytest.approx(.258, abs=.004), reason


def test_local_bend_cannot_rotate_a_heading_inherited_from_the_last_leg():
    estimator = Estimator(K, np.zeros(5), MOUNT)
    for i in (0, 1):
        _, seed, _ = observe(estimator, T0 + i * DT, length=460.)
    for i in range(2, 12):
        _, g, _ = observe(estimator, T0 + i * DT, length=200., slope=.20,
                          seed=seed, generation=8, segment=3)
    assert g["direction"] == pytest.approx([1., 0.])
    assert g["direction_quality"] >= .5


def test_moving_partial_views_can_jointly_supply_a_heading():
    """Each field of view is short. The combined visible extent exceeds 45 cm."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    for i in range(5):
        x = .04 * i
        _, g, _ = observe(estimator, T0 + i * DT, length=340., slope=.05,
                          raw=[x, 0., 1.025], u=330 - 50 * x)
        if i == 1:
            assert g["direction_quality"] < .5
    assert g["span"] >= .45 and g["direction_quality"] >= .5
    assert g["direction"] == pytest.approx(np.array([1., .05]) / math.hypot(1., .05))


def test_ack_commits_only_the_adopted_proposal_and_epoch_fences_queued_pixels():
    estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    observe(estimator, T0)
    _, accepted, _ = observe(estimator, T0 + DT)
    # Delay the first control echo until after a second proposal is produced.
    for i in (2, 3):
        hints, other, _ = observe(estimator, T0 + i * DT, u=460)
        assert hints["prediction"] is None
    assert other and accepted
    t = T0 + 4 * DT
    estimator.push(state(t, seed=accepted))
    hints = estimator.predict(t, SHAPE)
    assert hints["prediction"] == pytest.approx([330., 500.])
    assert hints["track"].stamp_ns == accepted["stamp_ns"]
    assert hints["track"].strength < .5  # Unacknowledged proposals contributed nothing.
    estimator.push(state(t + DT, generation=8, known=False))
    assert estimator.update(Detection(t, True, .95, "observed"))[0] is None
    with pytest.raises(ValueError, match="extnav"):
        estimator.predict(t + DT, SHAPE)
    changed = {"generation": 9, "session": "odin-b"}
    estimator.push(state(t + 2 * DT, **changed))
    with pytest.raises(ValueError, match="跨航段"):
        estimator.predict(t + DT, SHAPE)
    assert estimator.predict(t + 2 * DT, SHAPE)["prediction"] is None


def test_delayed_ack_on_duplicate_raw_and_recovery_from_evicted_seed():
    """ACKs apply before pose deduplication. An unknown seed can restore only raw geometry."""
    estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    proposals = []
    for i in range(20):
        stamp = T0 + i * DT
        _, geometry, _ = observe(estimator, stamp)
        if geometry:
            proposals.append(geometry)
    assert estimator._history is None and len(proposals) == 10
    assert list(estimator._pending) == [g["stamp_ns"] for g in proposals[-8:]]
    adopted = proposals[4]
    estimator.push(state(stamp, seed=adopted))
    assert estimator._history == adopted and estimator._track.stamp_ns == adopted["stamp_ns"]
    assert list(estimator._pending) == [g["stamp_ns"] for g in proposals[5:]]
    estimator.push(state(stamp, seed=adopted))
    assert len(estimator._pending) == 5
    estimator.push(state(stamp, seed=proposals[0]))
    assert estimator._history == proposals[0] and len(estimator._bins) == 1
    assert not estimator._pending and not estimator._track.strength and not estimator._votes
    estimator.push(state(stamp))
    assert estimator._history is None and not estimator._bins


def test_association_moves_with_camera_and_expires_separately_from_geometry():
    """After a lateral displacement the previous pixel column is a distractor."""
    estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    detector = Detector()
    image = np.full(SHAPE, 205, np.uint8)
    image[120:880, 323:338] = 25
    seed = None
    for i in range(6):
        stamp = T0 + i * DT
        estimator.push(state(stamp, seed=seed))
        observed = detector.detect(image, stamp, **estimator.predict(stamp, SHAPE))
        seed, _ = estimator.update(observed)
    assert seed
    stamp += DT
    moved = [0., .06, 1.025]
    estimator.push(state(stamp, raw=moved, seed=seed))
    move = estimator.predict(stamp, SHAPE)
    assert move["prediction"] == pytest.approx([390., 500.], abs=1.)
    image[120:880, 383:398] = 25
    hit = detector.detect(image, stamp, **move)
    assert hit.assisted and hit.segments[0][0] == pytest.approx(390., abs=1)
    updated, _ = estimator.update(hit)
    assert updated["point"][1] == pytest.approx(seed["point"][1], abs=.001)
    # Assisted real pixels can update geometry, but do not renew the association.
    later = stamp + 400_000_000
    estimator.push(state(later, raw=moved, seed=updated))
    cold = estimator.predict(later, SHAPE)
    assert cold["track"].stamp_ns == seed["stamp_ns"] and not cold["track"].at(later)
    assert cold["prediction"] == pytest.approx(move["prediction"], abs=1.)
    tie = detector.detect(image, later, **cold)
    assert not tie.valid and estimator.update(tie) == (None, "ambiguous")
    # A new epoch may inherit a trusted line but cannot inherit visual lock.
    estimator.push(state(later + DT, generation=8, seed=updated))
    assert not estimator.predict(later + DT, SHAPE)["track"].strength


def test_offline_and_echoed_history_match_on_identical_capture_stream():
    """Round-trip each accepted sample through the production wire representation."""
    replay = Estimator(K, np.zeros(5), MOUNT)
    worker = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    detector = Detector()
    seed = None
    events = []
    for i in range(12):
        t = T0 + i * DT
        packet = state(t, raw=[.05 * i, 0., 1.025], seed=seed)
        if i >= 7:
            packet.update(segment=3, generation=8, corrected=True, revision=1,
                          translation=[.6, -.12])
        gray = np.full(SHAPE, 215, np.uint8)
        if i not in (3, 4, 7):
            gray[120:880, 323:338] = 25
        replay.push(packet)
        worker.push(json.loads(json.dumps(packet)))
        hints = replay.predict(t, SHAPE)
        assert worker.predict(t, SHAPE) == hints
        detection = detector.detect(gray, t, **hints)
        geometry, reason = replay.update(detection)
        assert worker.update(detection) == (geometry, reason)
        events.append(reason)
        if geometry:
            seed = geometry
            packet["seed"] = seed
            worker.push(json.loads(json.dumps(packet)))
        assert worker._history == replay._history
        assert worker._bins.keys() == replay._bins.keys()
        for key, point in replay._bins.items():
            np.testing.assert_array_equal(worker._bins[key], point)
    assert events.count("no_line") == 3
    assert events.count("等待连续观测确认") == 3
    assert events.count("观测有效") == 6


def test_expired_pose_out_of_order_and_invalid_camera_fail_closed():
    estimator = Estimator(K, np.zeros(5), MOUNT)
    estimator.push(state(T0))
    estimator.predict(T0, SHAPE)
    with pytest.raises(ValueError, match="乱序"):
        estimator.predict(T0, SHAPE)
    with pytest.raises(ValueError, match="同步"):
        estimator.predict(T0 + 40_000_000, SHAPE)
    estimator.push(state(T0 + 2 * DT))
    assert "过期" in estimator.update(Detection(T0, False, 0., "no_line"))[1]
    estimator.push(state(T0 + 3 * DT, raw=[0., 0., -.1]))
    with pytest.raises(ValueError, match="高度"):
        estimator.predict(T0 + 3 * DT, SHAPE)
    with pytest.raises(ValueError, match="T_fcu_camera"):
        Estimator(K, np.zeros(5), np.eye(4) * 2)


@pytest.mark.parametrize("device_clock, limit_ms", ((False, 20), (True, 30)))
def test_clock_policy_uses_real_receipt_history_only_for_incompatible_epochs(device_clock, limit_ms):
    """Source ages are bounded even if a control tick repeats an old message."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    t = 1_800_000_000_000_000_000
    source = T0 if device_clock else t
    estimator.push(state(t, raw_ns=source, raw_arrival_ns=t))
    estimator.predict(t + limit_ms * 1_000_000, SHAPE)
    assert estimator.time_source == ("arrival_history" if device_clock else "header")
    assert estimator.sync_delta_ms == pytest.approx(limit_ms)
    # Even if a sender incorrectly re-stamps a duplicate it is not a new pose.
    later = t + limit_ms * 1_000_000 + 1
    estimator.push(state(later, raw_ns=source, raw_arrival_ns=later))
    with pytest.raises(ValueError, match="同步"):
        estimator.predict(later, SHAPE)
    assert estimator.sync_delta_ms is None
    estimator.push(state(t + DT, raw_ns=source + 1, raw_arrival_ns=t + DT))
    if device_clock:
        estimator.predict(t + DT, SHAPE)
        assert estimator.sync_delta_ms == 0
    else:
        # Equal-epoch delayed messages cannot bypass the header gate.
        with pytest.raises(ValueError, match="同步"):
            estimator.predict(t + DT, SHAPE)


def test_host_exposure_cannot_resurrect_an_old_boot_clock_sample():
    """The image timestamp is always host time, even when it reaches an old device stamp."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    device = T0 + 5_500_000_000
    estimator.push(state(T0, raw_ns=device))
    estimator.predict(T0, SHAPE)
    assert estimator.time_source == "arrival_history"
    estimator.push(state(device, raw_ns=device, raw_arrival_ns=T0))
    with pytest.raises(ValueError, match="同步"):
        estimator.predict(device, SHAPE)


@pytest.mark.parametrize("delay_ns", (-30_000_001, -30_000_000, 55_000_000))
def test_header_guard_distinguishes_early_receipt_from_genuine_delay(delay_ns):
    """A delayed image can use a genuinely late pose at its exact acquisition time."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    estimator.push(state(T0 - DT))
    estimator.push(state(T0, now_ns=T0 + max(0, delay_ns), raw_arrival_ns=T0 + delay_ns))
    if delay_ns < -30_000_000:
        with pytest.raises(ValueError, match="同步"):
            estimator.predict(T0, SHAPE)
    else:
        estimator.predict(T0, SHAPE)
        assert estimator.time_source == "header" and estimator.sync_delta_ms == 0.


@pytest.mark.parametrize("bad_first", [True, False])
def test_early_neighbor_cannot_contaminate_a_valid_header_match(bad_first):
    """Interpolation must validate both neighbors, even when the nearest pose is valid."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    for first in (True, False):
        bad = first == bad_first
        stamp = T0 + (-1 if first else 1) * (15_000_000 if bad else 5_000_000)
        receipt = T0 - 55_000_000 if bad else stamp
        estimator.push(state(stamp, raw_arrival_ns=receipt, raw=[.1 if bad else 0., 0., 1.025]))
    if not bad_first:
        # Receipt time went backwards. Even the good pre-rewind sample must be discarded.
        with pytest.raises(ValueError, match="过期"):
            estimator.predict(T0, SHAPE)
        return
    estimator.predict(T0, SHAPE)
    assert estimator.sync_delta_ms == pytest.approx(5.)
    assert estimator._frame.observed_at[0] == pytest.approx(0.)


def test_established_source_clock_cannot_switch_to_arrivals_after_a_jump():
    """Correct an initial outlier once, then retain the paired clock across deque eviction."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    t = 10 * T0
    estimator.push(state(t, raw_ns=T0))
    estimator.push(state(t + DT))
    estimator.predict(t + DT, SHAPE)
    assert estimator.time_source == "header"
    for i in range(70):
        now = t + 2 * DT + i * 10_000_000
        estimator.push(state(now, raw_ns=now + 6 * T0, generation=8))
    with pytest.raises(ValueError, match="同步"):
        estimator.predict(now, SHAPE)


@pytest.mark.parametrize("rollback_ns", [1, 1_000_000, 30_000_000, 100_000_000,
                                        250_000_000, 250_000_001])
def test_host_clock_rollback_fences_pending_images_and_vote_history(rollback_ns):
    """A continuing boot clock does not make old host time comparable to new frames."""
    estimator = Estimator(K, np.zeros(5), MOUNT, require_ack=True)
    t = 10 * T0
    seed = None
    for i in range(3):
        _, seed, _ = observe(estimator, t + i * DT, raw_ns=T0 + i * DT, seed=seed)
    assert estimator._pending and estimator._votes
    now = t + 2 * DT - rollback_ns
    estimator.push(state(now, raw_ns=T0 + 3 * DT, seed=seed))
    assert not estimator._pending and not estimator._votes and estimator._frame is None
    assert estimator._history is None
    assert len(estimator._poses) == 1
    estimator.predict(now, SHAPE)
    assert estimator.time_source == "arrival_history"


def test_replay_on_host_rewind_cannot_refresh_a_pose_or_reclassify_its_clock():
    """Clear the pose buffer independently of the stream's paired-clock evidence."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    estimator.push(state(T0))
    estimator.predict(T0, SHAPE)
    now = T0 - 1_000_000
    estimator.push(state(now, raw_ns=T0))
    estimator.push(state(now + 1, raw_ns=T0))
    with pytest.raises(ValueError, match="同步"):
        estimator.predict(now + 1, SHAPE)
    estimator.push(state(now + DT, raw_ns=now + DT + 10 * T0, generation=8, session="odin-b"))
    with pytest.raises(ValueError, match="同步"):
        estimator.predict(now + DT, SHAPE)


def test_boot_timestamp_without_receipt_history_cannot_substitute_tick_time():
    t = 1_800_000_000_000_000_000
    estimator = Estimator(K, np.zeros(5), MOUNT)
    estimator.push(state(t, raw_ns=T0, raw_arrival_ns=0))
    with pytest.raises(ValueError, match="同步"):
        estimator.predict(t, SHAPE)
    for i in (1, 2):
        frame = t + i * DT
        for sign in (-1, 1):
            arrival = frame + sign * 10_000_000
            estimator.push(state(arrival + 1_000_000, raw_ns=arrival - t + T0,
                                 raw_arrival_ns=arrival, raw=[sign * .02, 0., 1.025]))
        estimator.predict(frame, SHAPE)
        geometry, _ = estimator.update(Detection(frame, True, .9, "observed",
                                                ((330., 300., 330., 700.),), 15))
    assert geometry["observed_at"] == pytest.approx([0., 0.])
    assert estimator.time_source == "arrival_history"
    assert estimator.sync_delta_ms == pytest.approx(10.)


def test_replayed_raw_stamp_does_not_relocate_a_tape_observation():
    """A changed duplicate cannot revise the image pose. The native reference owns the guard."""
    estimator = Estimator(K, np.zeros(5), MOUNT)
    observe(estimator, T0)
    second = T0 + DT
    estimator.push(state(second))
    _, proposal, _ = observe(estimator, second + 10_000_000,
                             raw_ns=second, raw=[0., .13, 1.025])
    assert proposal["observed_at"] == [0., 0.]
