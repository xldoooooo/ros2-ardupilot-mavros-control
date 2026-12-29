"""Replay synthetic camera timing through the real estimator, wire codec and line reference."""
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
import pytest

from line_follow.detector import Detection
from line_follow.worker import Vision
from tests.support.line_geometry import PROFILE, SHAPE

# The driver links this worktree's native library, even on a camera-free host.
pytestmark = pytest.mark.integration
# Production acquisition clocks are nanoseconds. All inputs below are integer control ticks.
TICK_MS = 10
# Establish a straight fit at 1 m/s before observing a competing parallel tape.
LOCK = tuple(range(0, 60 * 8, 8))
CHALLENGE = tuple(LOCK[-1] + 30 * i for i in range(1, 30))


@pytest.fixture(scope="module")
def consumer(tmp_path_factory):
    """Link the disconnected driver against this worktree's actual native control library."""
    root = Path(__file__).resolve().parents[2]
    binary = tmp_path_factory.mktemp("line-timeline") / "consumer"
    source = root / "src/onboard_control"
    library = root / "install/onboard_control/lib/libdob_controller.a"
    assert library.is_file(), "Build this worktree with bash tests/build_native.sh --packages onboard_control"
    subprocess.run(["g++", "-std=c++17", "-I/usr/include/eigen3", "-I", source / "include",
                    "-I", source / "src", root / "tests/support/line_timeline.cpp", library,
                    "-o", binary], check=True)
    return binary


@pytest.mark.parametrize("lead_ns", [0, 150_000_000, 400_000_000, 5_000_000_000,
                                    5_000_000_001, 5_500_000_000])
def test_moving_camera_cannot_confirm_a_tape_at_an_old_pose(consumer, lead_ns):
    """Feed real JPEGs at 10 Hz through the 100 Hz worker protocol during a 0.3 m/s traverse."""
    vision = Vision(PROFILE)
    tape_y = .15  # Stationary tape in raw XY, in metres.
    pending = None
    accepted, biases, matches = [], [], []
    with subprocess.Popen([consumer], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as peer:
        for tick in range(102):
            y = -.15 + .003 * tick
            request = dict(capture=True, x=0., y=y, header_shift_ns=lead_ns)
            if pending:
                request["reply"] = pending
            print(json.dumps(request), file=peer.stdin, flush=True)
            out = json.loads(peer.stdout.readline())
            assert not out["guard"]
            if out.get("accepted"):
                accepted.append(tick - 1)
                geometry = pending["geometry"]
                biases.append((geometry["observed_at"][1] - (y - .003), geometry["point"][1] - tape_y))
            pending = None
            state = out["state"]
            vision.estimator.push(state)
            if tick % 10 == 0:
                gray = np.full(SHAPE, 210, np.uint8)
                center = 500 + round(1000 * (y - tape_y))
                gray[60:940, center - 7:center + 8] = 25
                pending = vision.process(cv2.imencode(".jpg", gray)[1], state["now_ns"], state)
                matches.append((vision.estimator.time_source, vision.estimator.sync_delta_ms,
                                pending["reason"]))
        peer.stdin.close()
        assert peer.wait(timeout=5) == 0
    print("header shift ns", lead_ns, "accepted", accepted, "pose/tape errors m", biases)
    assert accepted == ([] if 0 < lead_ns <= 5_000_000_000 else list(range(10, 101, 10)))
    for source, delta, reason in matches:
        if 0 < lead_ns <= 5_000_000_000:
            assert "同步" in reason and delta is None
        else:
            assert source == ("arrival_history" if lead_ns else "header")
            assert delta == 0.
    for pose_error, tape_error in biases:
        assert abs(pose_error) < 1.e-12 and abs(tape_error) < .001


class Tape:
    """An ideal independent detection, eliminating image noise from the timing comparison."""
    offset = 0.

    def detect(self, gray, stamp_ns, **hints):
        """Report the measured centreline at 1 mm per original pixel."""
        u = 500. - self.offset * 1000
        return Detection(stamp_ns, True, .85, "observed", ((u, 800., u, 200.),), 15.)


def replay(consumer, scenario, captures, delays=(1,), last_shift=0.):
    """Return accepted, conflicting and protected frames, indexed by capture and receipt ticks."""
    tape = Tape()
    vision = Vision(PROFILE, detector=tape)
    image = np.zeros(SHAPE, np.uint8)
    pending = {}
    conflicts, guards, outcomes = [], [], []
    mapped, error = False, 0.
    x = 0.  # Integrate speed to reproduce the original floating-point boundary case.
    with subprocess.Popen([consumer], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as peer:
        for tick in range(captures[-1] + max(delays) + 1):
            # A pose replay, not a model of vehicle dynamics. The slower case separates
            # capture displacement (1.176 m) from a delayed receipt (1.2544 m).
            if scenario == "sampled":
                x = tick * TICK_MS / 1000.
            if tick == captures[-1]:
                x += last_shift
            step = dict(x=x, capture=tick in captures)
            x += (.98 if scenario == "slow" else 1.) * TICK_MS / 1000.
            if scenario == "jump" and tick == captures[-1]:
                step["jump"] = True
            if scenario == "rebase" and tick == CHALLENGE[12]:
                step["rebase"] = True
            capture, reply = pending.pop(tick, (None, None))
            if reply is not None:
                step["reply"] = reply
            print(json.dumps(step), file=peer.stdin, flush=True)
            out = json.loads(peer.stdout.readline())
            if step["capture"]:
                data = out["state"]
                vision.estimator.push(data)
                branch = tick in CHALLENGE
                tape.offset = .15 if branch != (scenario == "switch") else 0.
                response = vision.process(image, data["now_ns"], data)
                delay = delays[CHALLENGE.index(tick) % len(delays)] if branch else 1
                pending[tick + delay] = (tick, response)
            if reply:
                outcomes.append((capture, tick, out["reason"], out["accepted"]))
                if reply.get("unresolved"):
                    conflicts.append(capture)
            if out["guard"]:
                guards.append((capture, tick, out["reason"]))
                break
            mapped = out["mapped"]
            error = max(error, abs(out["y"]))
        peer.stdin.close()
        assert peer.wait(timeout=5) == 0
    print(scenario, delays, "conflicts", conflicts, "guards", guards,
          "mapped", mapped, "max |reference y|", error)
    return conflicts, guards, outcomes, mapped, error


@pytest.mark.parametrize("scenario", ["integrated", "sampled", "slow"])
def test_delay_jitter_does_not_erase_a_continuous_dispute(consumer, scenario):
    """The same independent positions must trigger at the same captured distance."""
    jitter_delays = (1, 1, 1, 9, 1) if scenario == "slow" else (1, 9)
    steady, jitter = (replay(consumer, scenario, LOCK + CHALLENGE, delays)
                      for delays in ((1,), jitter_delays))
    for conflicts, guards, outcomes, mapped, error in (steady, jitter):
        assert mapped and error == pytest.approx(0.)
        assert sum(a for _, _, _, a in outcomes) == len(LOCK) - 1
        assert len(guards) == 1 and "持续冲突" in guards[0][2]
        assert guards[0][0] == conflicts[-1]
        distance = (conflicts[-1] - conflicts[0]) * TICK_MS * (.98 if scenario == "slow" else 1.) / 1000.
        assert 1.2 <= distance <= 1.5
    assert steady[0] == jitter[0]


@pytest.mark.parametrize("scenario", ["sampled", "integrated"])
@pytest.mark.parametrize("shift", [-1.e-9, 0., 1.e-9])
def test_inclusive_dispute_distances_at_the_final_exposure(consumer, scenario, shift):
    """No following frame can rescue a rounded-down 2.4 m fit or 1.2 m protection check."""
    first = CHALLENGE[0] + 240  # Exactly 2.4 m of independent challenger travel.
    end = first + 120  # Another 1.2 m, at 100 Hz and 1 m/s.
    challenger = LOCK + tuple(t for t in CHALLENGE if t <= first)
    conflicts, guards, _, _, _ = replay(consumer, scenario, challenger, (1, 9), shift)
    assert not guards and bool(conflicts) == (shift >= 0.)
    frames = LOCK + tuple(t for t in CHALLENGE if t <= end)
    conflicts, guards, _, _, _ = replay(consumer, scenario, frames, (1, 9), shift)
    assert conflicts[0] == first and conflicts[-1] - conflicts[0] == 120
    assert bool(guards) == (shift >= 0.)


@pytest.mark.parametrize("scenario", ["gap", "rebase", "switch", "stale", "jump"])
def test_dispute_requires_the_same_epoch_and_fresh_independent_support(consumer, scenario):
    """No missing interval or rejected sample can extend a challenge or renew an anchor."""
    captures = LOCK + CHALLENGE
    delays = (1, 9)
    if scenario == "gap":
        captures = LOCK + CHALLENGE[:12] + CHALLENGE[16:28]
    elif scenario == "rebase":
        captures = LOCK + CHALLENGE[:24]
    elif scenario == "stale":
        delays = (13,)
    elif scenario == "jump":
        captures = LOCK
    conflicts, guards, outcomes, mapped, error = replay(consumer, scenario, captures, delays)
    if scenario == "jump":
        assert mapped and len(guards) == 1 and "不连续" in guards[0][2]
        return
    assert mapped and not guards
    if scenario == "switch":
        assert not conflicts and any(r == "重新确认直线" and a for _, _, r, a in outcomes)
        assert 0 < error < .22
    elif scenario == "stale":
        assert all("过期" in r and not a for c, _, r, a in outcomes if c in CHALLENGE)
    else:
        assert conflicts and conflicts[-1] - conflicts[0] > 120


def test_actual_capture_gap_explains_missing_confirmation_and_recovers(consumer):
    """L3: report the observed 360 ms gap, continue straight, then accept after an 80 ms gap."""
    _, guards, outcomes, _, _ = replay(consumer, "low-rate", (0, 36, 72, 80))
    assert not guards
    assert [a for _, _, _, a in outcomes] == [False, False, False, True]
    assert all("350 ms" in r for _, _, r, _ in outcomes[1:3])
    assert "350 ms" not in outcomes[-1][2]
