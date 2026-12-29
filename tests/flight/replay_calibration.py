"""Replay E against the real executor with independent, fictitious FCU and extnav streams."""

from unittest.mock import Mock

import pytest
from rclpy.time import Time

from tests.support.avoidance_node import avoidance_node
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
    h = calibration_node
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
    applied = h.node.get_clock().now()
    h.finish_calibration()
    h.until(lambda: h.status[-1].calibration_detail != sampling.calibration_detail)
    assert h.status[-1].calibration_active and h.status[-1].local_position_valid

    def results():
        """Use the reliable command result stream even if a status sample is lost."""
        return [r for r in h.results if r.command == "waypoints"
                and r.sequence == sampling.active_command_sequence]

    if not paused:
        h.until(lambda: h.status[-1].waypoint_index == 2)
        assert not h.status[-1].calibration_active and not h.land_calls
        return

    # Wait through the actual timeout so checking only the final index cannot miss an early advance.
    h.until(lambda: h.land_calls and not h.status[-1].local_position_valid
            and any(r.final for r in results()))
    assert h.land_calls == ["LAND"]
    final = results()[-1]
    assert final.final and final.status == final.STATUS_CANCELLED
    advances = [(Time.from_msg(r.header.stamp) - applied).nanoseconds / 1e9
                for r in results() if r.waypoint_index == 2 and not r.final]
    assert not advances, f"Advanced to waypoint 2 after {advances} s without new FCU {paused}"
    assert final.waypoint_index == 1 and not any(s.waypoint_index == 2 for s in h.status)
