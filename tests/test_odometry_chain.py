"""Feed synthetic post-decode Odin observations into the production localization chain."""
# ruff: noqa: F401,F811  # pytest resolves the imported fixtures by name.
import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node
from tests.support.odometry_chain import RAW_TOPIC, check_odometry_chain, observations

pytestmark = pytest.mark.integration


@pytest.mark.parametrize("avoidance_node", [{"waypoint_hold_seconds": .1}], indirect=True)
@pytest.mark.parametrize("calibration_node", ["native_extnav"], indirect=True)
def test_raw_match_application_and_independent_fcu_readback(observations):
    """The image match, active correction, frozen sample and FCU convergence are separate facts."""
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    h, _ = observations
    raw = h.node.create_publisher(Odometry, RAW_TOPIC, qos_profile_sensor_data)
    h.until(lambda: raw.get_subscription_count() >= 3)  # Native capture, extnav and controller.
    check_odometry_chain(observations, lambda msg, _: raw.publish(msg))


@pytest.mark.parametrize("calibration_node", ["native_extnav"], indirect=True)
def test_live_raw_and_extnav_do_not_adopt_replays_as_a_restarted_clock(observations):
    """A local calibration fault and a bridge session change require different evidence."""
    from correction_interfaces.msg import ExtnavCorrectionStatus
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    h, receiver = observations
    status = []
    raw = h.node.create_publisher(Odometry, RAW_TOPIC, qos_profile_sensor_data)
    h.node.create_subscription(ExtnavCorrectionStatus, "/extnav/correction_status", status.append, 10)
    h.until(lambda: status and raw.get_subscription_count() >= 3)

    def send(stamp, x):
        """Offer the same source time and position to both real DDS consumers."""
        message = Odometry(child_frame_id="fcu")
        message.header.frame_id = "odom"
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
        message.pose.pose.position.x = x
        message.pose.pose.orientation.w = 1.
        raw.publish(message)

    first = 10_000_000_000
    send(first, 0.)
    h.until(lambda: receiver.snapshot().valid and status[-1].raw_messages == 1)
    before = receiver.snapshot()
    bridge = status[-1].odin_session_id
    for stamp in (first, first-100_000_000, first-500_000_000):
        send(stamp, .13)
    h.until(lambda: not receiver.snapshot().valid)
    assert receiver.snapshot().received == before.received and receiver.snapshot().transform[3] == 0.
    assert receiver.faults() == [("任务 Odin header 时间戳回退", True)]
    next_stamp = first+10_000_000
    send(next_stamp, .2)
    h.until(lambda: receiver.snapshot().valid and status[-1].raw_messages >= 2)
    assert receiver.snapshot().session != before.session and receiver.snapshot().header == next_stamp
    assert status[-1].odin_session_id == bridge and status[-1].raw_messages == 2
    h.until(lambda: not status[-1].odin_available)
    delivered = receiver.snapshot().received
    send(next_stamp, .4)
    h.until(lambda: not receiver.snapshot().valid)
    assert receiver.snapshot().received == delivered and receiver.snapshot().transform[3] == .2
    send(next_stamp-2_500_000, .6)
    # begin_session emits a status before the first new sample is counted and frozen.
    h.until(lambda: receiver.snapshot().valid and status[-1].odin_available
            and status[-1].raw_messages >= 3 and status[-1].final_sample_available)
    assert receiver.snapshot().transform[3] == .6 and status[-1].raw_messages == 3
    assert status[-1].odin_session_id and status[-1].odin_session_id != bridge
    assert not h.land_calls
