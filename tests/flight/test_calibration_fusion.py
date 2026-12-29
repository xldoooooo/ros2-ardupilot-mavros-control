"""Check fusion against the real executor with independent, fictitious FCU and extnav streams."""

from copy import deepcopy
from time import sleep
from unittest.mock import Mock

import pytest
from rclpy.time import Time

from tests.support.avoidance_node import avoidance_node, tracking_ages
from tests.support.calibration_node import calibration_node, execute, point

pytestmark = pytest.mark.integration


@pytest.mark.parametrize("avoidance_node", [{
    # The reviewed hold fits within the telemetry timeout. Observe the transition at 50 Hz.
    "waypoint_hold_seconds": .30, "pose_timeout_seconds": .50,
    "waypoint_tolerance": .30, "status_frequency": 50.,
}], indirect=True)
@pytest.mark.parametrize("paused,offset", [
    pytest.param((), .05, id="fresh"),
    pytest.param(("pose",), .05, id="no-pose"),
    pytest.param(("velocity_local",), .05, id="no-velocity"),
    pytest.param(("pose", "velocity_local"), .05, id="neither"),
    pytest.param(("pose", "velocity_local"), .70, id="outside-tolerance"),
])
def test_e_fusion_needs_post_application_fcu_samples(calibration_node, monkeypatch, paused, offset):
    """A small correction must not turn pre-application FCU samples into arrival evidence."""
    import numpy as np

    h = calibration_node
    samples = h.tracking_samples()
    assert execute(h, [point(), point(1.4, calibration=False)]).accepted
    h.until(lambda: h.starts and h.status[-1].calibration_job_id == h.calibration.job_id)
    sampling = h.status[-1]
    assert sampling.calibration_active and sampling.waypoint_index == 1
    # Drop only the selected FCU streams before the application ACK. Raw Odin and extnav continue.
    drops = {name: Mock() for name in paused}
    for name, drop in drops.items():
        monkeypatch.setattr(h.pubs[f"local_position/{name}"], "publish", drop)
    h.until(lambda: all(drop.called for drop in drops.values()))
    h.external_x = offset
    first = len(h.attitudes)
    samples.clear()
    applied = h.node.get_clock().now()
    h.finish_calibration()
    h.until(lambda: h.status[-1].calibration_detail != sampling.calibration_detail)
    assert h.status[-1].calibration_active and h.status[-1].local_position_valid

    def results():
        """Use the reliable command result stream even if a status sample is lost."""
        return [r for r in h.results if r.command == "waypoints"
                and r.sequence == sampling.active_command_sequence]

    def report():
        """Compare the first advance or terminal result with the simulated ACK and actual outputs."""
        stamps = [Time.from_msg(m.header.stamp).nanoseconds for m in h.attitudes[first:]]
        gaps = np.diff(stamps) * 1.e-6
        events = [(r.waypoint_index, r.final, (Time.from_msg(r.header.stamp) - applied).nanoseconds / 1e6)
                  for r in results() if r.final or r.waypoint_index == 2]
        print("fusion", paused, offset, "index,final,ms", events, "land", len(h.land_calls),
              "outputs", len(stamps), "p50,p95,p99,max_ms", np.percentile(gaps, [50, 95, 99, 100]),
              "deadline_delta", h.status[-1].deadline_miss_count - sampling.deadline_miss_count,
              tracking_ages(samples))

    if not paused:
        h.until(lambda: h.status[-1].waypoint_index == 2)
        h.until(lambda: any(r.waypoint_index == 2 and not r.final for r in results()))
        report()
        assert not h.status[-1].calibration_active and not h.land_calls
        return

    # Wait through the actual timeout so checking only the final index cannot miss an early advance.
    h.until(lambda: h.land_calls and not h.status[-1].local_position_valid
            and any(r.final for r in results()))
    report()
    assert h.land_calls == ["LAND"]
    final = results()[-1]
    assert final.final and final.status == final.STATUS_CANCELLED
    advances = [(Time.from_msg(r.header.stamp) - applied).nanoseconds / 1e9
                for r in results() if r.waypoint_index == 2 and not r.final]
    assert not advances, f"Advanced to waypoint 2 after {advances} s without new FCU {paused}"
    assert final.waypoint_index == 1 and not any(s.waypoint_index == 2 for s in h.status)


# Shorter than the FCU timeout so the two checks cannot substitute for one another.
_HOLD = .30


def _start_calibration(h):
    """Wait for the sampling job before withholding or corrupting exactly one input."""
    assert execute(h, [point(), point(1.4, calibration=False)]).accepted
    h.until(lambda: h.starts and h.status[-1].calibration_job_id == h.calibration.job_id)
    assert h.status[-1].waypoint_index == 1 and h.status[-1].calibration_active


def _advance_after(h, recovery, hold=_HOLD):
    """Measure the executor's first reliable transition, independent of status polling."""
    def advances():
        """Collect only the progress of this two-point task."""
        return [Time.from_msg(r.header.stamp) for r in h.results
                if r.command == "waypoints" and r.waypoint_index == 2 and not r.final]

    h.until(lambda: advances() and h.status[-1].waypoint_index == 2)
    delay = (advances()[0] - recovery).nanoseconds / 1e9
    print(f"recovery_to_next={delay:.6f}s land={len(h.land_calls)}")
    assert delay >= hold
    assert not h.land_calls and len(h.starts) == 1


@pytest.mark.parametrize("avoidance_node", [{
    "waypoint_hold_seconds": _HOLD, "pose_timeout_seconds": .50, "status_frequency": 50.,
}], indirect=True)
@pytest.mark.parametrize("stream,late", [
    ("pose", False), ("velocity_local", False), ("pose", True), ("velocity_local", True),
])
def test_delayed_fcu_requires_full_dwell_after_first_new_sample(calibration_node, monkeypatch, stream, late):
    """A late packet stamped before application is not evidence even for a zero correction."""
    h = calibration_node
    _start_calibration(h)
    publisher = h.pubs[f"local_position/{stream}"]
    send = publisher.publish
    frozen = h.node.get_clock().now().to_msg()
    resume = False

    def deliver(message):
        """Withhold one channel or keep replaying the same pre-application sample."""
        if resume or late:
            message.header.stamp = h.node.get_clock().now().to_msg() if resume else frozen
            send(message)

    monkeypatch.setattr(publisher, "publish", deliver)
    h.spin(.05)
    h.finish_calibration()
    h.until(lambda: "自动校准已应用" in h.status[-1].calibration_detail)
    h.spin(.16)
    recovery = h.node.get_clock().now()
    resume = True
    _advance_after(h, recovery)


@pytest.mark.parametrize("avoidance_node", [{
    "waypoint_hold_seconds": _HOLD, "pose_timeout_seconds": .50, "status_frequency": 50.,
}], indirect=True)
@pytest.mark.parametrize("stream,early", [
    ("pose_fcu", True), ("velocity_fcu", True),
    ("pose", False), ("velocity_local", False), ("pose_fcu", False), ("velocity_fcu", False),
])
def test_fusion_requires_observations_through_the_dwell(calibration_node, monkeypatch, stream, early):
    """Neither one post-ACK callback nor an early packet with a leading stamp covers the dwell."""
    h = calibration_node
    _start_calibration(h)
    publisher, = [p for p in h.node.publishers if p.topic_name.endswith("/" + stream)]
    send = publisher.publish
    sent = []
    allow_one = early

    def once(message):
        """Keep the other three clocks running even when the publishers share a header."""
        if not allow_one or sent:
            return
        packet = deepcopy(message)
        sent.append(h.node.get_clock().now())
        if early:
            # Within the existing 500 ms timeout but on the wrong side of application.
            packet.header.stamp = Time(nanoseconds=sent[0].nanoseconds + 200_000_000).to_msg()
        send(packet)

    monkeypatch.setattr(publisher, "publish", once)
    if early:
        h.until(lambda: bool(sent))
        h.spin(.04)
    h.external_x = .05
    ack = h.node.get_clock().now()
    h.finish_calibration()
    h.until(lambda: "自动校准已应用" in h.status[-1].calibration_detail)
    allow_one = True
    h.spin(.62)
    assert len(sent) == 1 and (sent[0] < ack) == early
    events = [(r.waypoint_index, r.final, (Time.from_msg(r.header.stamp) - ack).nanoseconds / 1e6)
              for r in h.results if r.command == "waypoints" and (r.waypoint_index == 2 or r.final)]
    print(stream, "early" if early else "once", "events", events, "LAND", h.land_calls)
    assert not any(index == 2 for index, _, _ in events)
    assert not any(s.waypoint_index == 2 for s in h.status)
    if stream == "pose_fcu":
        # A pose-only interruption blocks fusion. Existing velocity and FCU timeouts still protect.
        monkeypatch.setattr(publisher, "publish", send)
        _advance_after(h, h.node.get_clock().now())
    else:
        assert h.land_calls == ["LAND"]


@pytest.mark.parametrize("avoidance_node", [{
    "waypoint_hold_seconds": _HOLD, "status_frequency": 50.,
}], indirect=True)
@pytest.mark.parametrize("loss", ["sample", "job", "revision", "session"])
def test_fusion_does_not_count_interrupted_evidence(calibration_node, loss):
    """Never combine dwell intervals across a missing sample or a different transaction."""
    h = calibration_node
    _start_calibration(h)
    h.finish_calibration()
    h.until(lambda: "自动校准已应用" in h.status[-1].calibration_detail)
    h.spin(.12)
    ext, status = h.extnav, h.calibration
    if loss == "sample":
        ext.final_sample_available = False
    elif loss == "job":
        status.job_id = "another-job"
    elif loss == "revision":
        # A self-consistent new pair cannot replace the application's frozen revision.
        ext.revision = ext.final_sample_revision = status.extnav_revision = ext.revision + 1
    else:
        status.odin_session_id = "earlier-device"
    h.spin(.40)
    still_here = h.status[-1].waypoint_index
    recovery = h.node.get_clock().now()
    ext.final_sample_available = True
    status.job_id = ext.applied_job_id
    status.odin_session_id = ext.odin_session_id
    if loss == "revision":
        ext.revision = ext.final_sample_revision = status.extnav_revision = ext.revision - 1
    _advance_after(h, recovery)
    assert still_here == 1


@pytest.mark.parametrize("avoidance_node", [{
    "waypoint_hold_seconds": .1, "pose_timeout_seconds": .5, "status_frequency": 50.,
}], indirect=True)
@pytest.mark.parametrize("stream,bridge_first", [("raw", False), ("velocity", False), ("raw", True)])
def test_unrelated_job_while_applying(calibration_node, stream, bridge_first):
    """Physical hold must not stop tracking inputs if a different job starts reporting."""
    h = calibration_node
    _start_calibration(h)
    if bridge_first:
        h.calibration.job_id = "other"
        h.calibration.state = h.calibration.STATE_FAILED
        h.extnav.revision += 1
    else:
        h.calibration.state = h.calibration.STATE_APPLYING
    h.position_x = .2
    h.until(lambda: h.status[-1].target_position.x > .19)
    h.calibration.job_id = "other"
    h.spin(.08)
    h.position_x = .35
    if stream == "raw":
        h.publish_raw = False
    else:
        h.publish_velocity = False
    h.spin(.2)
    target = h.status[-1].target_position.x
    h.spin(.52)
    print(f"applying stream={stream} target={target:.3f} lands={h.land_calls}")
    assert abs(target - .35) < 1e-6
    assert h.land_calls == ["LAND"]
    assert not any(s.waypoint_index == 2 for s in h.status)


@pytest.mark.parametrize("avoidance_node,delivery,hold", [
    ({"waypoint_hold_seconds": hold, "pose_timeout_seconds": .5, "status_frequency": 50.}, case, hold)
    # The short paired replay exposes a rollback hidden between consecutive control ticks.
    for case, hold in (("repeat", .6), ("pair", .3), ("future", .3), ("backlog", .6),
                       ("backlog", .3), ("leading-backlog", .3))
], indirect=["avoidance_node"])
@pytest.mark.parametrize("stream", ["pose", "velocity_local", "pose_fcu", "velocity_fcu"])
def test_one_repeated_post_ack_sample(calibration_node, monkeypatch, stream, delivery, hold):
    """One bad stream must interrupt the dwell even when the other three are current."""
    h = calibration_node
    _start_calibration(h)
    h.external_x = .7
    h.finish_calibration()
    h.until(lambda: "自动校准已应用" in h.status[-1].calibration_detail)
    publisher, = [p for p in h.node.publishers if p.topic_name.endswith("/" + stream)]
    send = publisher.publish
    frozen = h.node.get_clock().now().nanoseconds
    # A leading clock must still advance for the duration of the dwell.
    lead_ns = 400_000_000 if delivery == "leading-backlog" else 0
    delivered = 0

    def repeated(message):
        """Corrupt one clock without mutating headers shared by the bridge doubles."""
        nonlocal delivered
        packet = deepcopy(message)
        delivered += 1
        stamp = frozen
        if delivery == "pair":
            packet.header.stamp = Time(nanoseconds=frozen).to_msg()
            send(packet)
            sleep(.0005)
            stamp += 1_000_000
        elif delivery == "future":
            stamp = h.node.get_clock().now().nanoseconds + 120_000_000_000
        elif delivery in ("backlog", "leading-backlog"):
            stamp += lead_ns + delivered * 1_000_000
        packet.header.stamp = Time(nanoseconds=stamp).to_msg()
        send(packet)

    with monkeypatch.context() as patch:
        patch.setattr(publisher, "publish", repeated)
        h.external_x = 0.
        # Let the slow source exceed the existing timeout before restoring a current stream.
        h.spin(hold + .25 + lead_ns * 1.e-9)
        held = h.status[-1].waypoint_index
    assert delivered > 1
    recovery = h.node.get_clock().now()
    if stream == "pose":
        def current(message):
            """Restore a stamped pose stream in this otherwise unstamped double."""
            message.header.stamp = h.node.get_clock().now().to_msg()
            send(message)

        monkeypatch.setattr(publisher, "publish", current)
    _advance_after(h, recovery, hold)
    assert held == 1


@pytest.mark.parametrize("avoidance_node", [{
    "waypoint_hold_seconds": .30, "pose_timeout_seconds": .50, "status_frequency": 50.,
}], indirect=True)
@pytest.mark.parametrize("rewind", [0, 100, 500, None])
def test_raw_during_application(calibration_node, monkeypatch, rewind):
    """Only an advancing raw source may replace the anchor input or refresh its deadline."""
    h = calibration_node
    publisher, = [p for p in h.node.publishers if p.topic_name == "/odin1/odometry_highfreq"]
    send = publisher.publish
    frozen = latest = None

    def duplicate(message):
        """Deliver valid packets while running the clock, then change only the old pose."""
        nonlocal latest
        if frozen is not None:
            # Replace the stamp object instead of changing the shared service and bridge stamp.
            stamp = 0 if rewind is None else frozen - rewind * 1_000_000
            message.header.stamp = Time(nanoseconds=stamp).to_msg()
            message.pose.pose.position.x = .13
            return send(message)
        latest = Time.from_msg(message.header.stamp).nanoseconds
        send(message)

    monkeypatch.setattr(publisher, "publish", duplicate)
    _start_calibration(h)
    h.external_x = .7
    h.finish_calibration()
    h.until(lambda: "自动校准已应用" in h.status[-1].calibration_detail)
    h.spin(.1)
    frozen = latest
    h.spin(.2)
    error = h.status[-1].target_position.x
    first = h.status[-1]
    assert first.calibration_active and first.waypoint_index == 1
    early = list(h.land_calls)
    if rewind:
        frozen = None
        h.external_x = 0.
        h.until(lambda: h.status[-1].waypoint_index == 2 or h.land_calls)
    else:
        h.spin(.45)
    fault = "unstamped" if rewind is None else f"{rewind}ms"
    print(f"raw_rewind={fault} target_during_replay={error:.6f} early={early} land={h.land_calls}")
    assert not early and abs(error) < 1e-6
    assert h.land_calls == ([] if rewind else ["LAND"])
    if rewind:
        assert h.status[-1].waypoint_index == 2
    else:
        # Failure retires the waypoint task. Its idle status no longer displays point one.
        results = [r for r in h.results if r.command == "waypoints"
                   and r.sequence == first.active_command_sequence]
        final, = [r for r in results if r.final]
        assert final.status == final.STATUS_FAILED and "原始Odin" in final.message
        assert not any(r.waypoint_index == 2 for r in results)
        assert not any(s.waypoint_index == 2 for s in h.status)
        assert not h.status[-1].calibration_active and h.status[-1].waypoint_index == 0
