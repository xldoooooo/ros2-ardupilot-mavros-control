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
