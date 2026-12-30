"""Shared evidence for decoded FCU odometry and the optional Odin packet replay."""
import json
import os
import subprocess

import pytest

from tests.support.calibration_node import execute, point
from tests.support.extnav import _stamp_ns, native_executable

# Synthetic FCU-centred odometry is already in odom. The fixed origin puts the second sample at home.
ORIGIN = (.125, -.0625, .05)
RAW_TOPIC = "/odin1/odometry_highfreq"


@pytest.fixture
def observations(calibration_node, tmp_path):
    """Share one isolated DDS domain with the executor and fictitious MAVROS endpoints."""
    from _correction_native import OdometryCapture

    h = calibration_node
    domain = h.node.context.get_domain_id()
    receiver = OdometryCapture(4., 20., 30., 5., "replay", lambda: None)
    args = [str(native_executable()), "--ros-args",
            "-r", f"/mavros/vision_pose/pose:={h.mavros}/vision_pose/pose"]
    for axis, value in zip("xyz", ORIGIN):
        args.extend(["-p", f"odin_{axis}:={value}"])
    with (tmp_path / "extnav.log").open("w") as log:
        process = subprocess.Popen(args, env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
                                   stdout=log, stderr=log)
        try:
            receiver.start(RAW_TOPIC, "/", domain, False)
            yield h, receiver
        finally:
            receiver.shutdown()
            process.terminate()
            process.wait(timeout=10)


def check_odometry_chain(observations, send):
    """A camera can select an older sample. An applied correction still awaits FCU feedback."""
    from correction_interfaces.msg import ExtnavCorrectionStatus
    from correction_interfaces.srv import SetCorrection
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String

    h, receiver = observations
    node = h.node
    apply = node.create_client(SetCorrection, "/extnav/set_correction")
    status, corrected, vision, poses, velocities = [], [], [], [], []
    node.create_subscription(ExtnavCorrectionStatus, "/extnav/correction_status", status.append, 10)
    node.create_subscription(Odometry, RAW_TOPIC + "_corrected", corrected.append, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, h.mavros + "/vision_pose/pose", vision.append, 10)
    node.create_subscription(PoseStamped, "/extnav/pose_fcu", poses.append, 10)
    node.create_subscription(TwistStamped, "/extnav/velocity_fcu", velocities.append, 10)

    # Bind the driver's separate navigation identity before the test double reports flight.
    h.state.armed = False
    h.until(lambda: not h.status[-1].armed)
    driver = node.create_publisher(String, "/odin1/navigation_status",
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    connection = dict(mode="odom", session_id="synthetic-driver-1", map_path="replay",
                      connected=True, localized=False, tf_age_seconds=-1.)
    driver.publish(String(data=json.dumps(connection)))
    h.until(lambda: h.status[-1].navigation_map == "replay")
    h.state.armed = True
    h.until(lambda: h.status[-1].armed and apply.service_is_ready() and status
            and node.count_publishers(RAW_TOPIC) == 1 and node.count_subscribers(RAW_TOPIC) >= 3)

    # Native discovery can outlast the fixture's lease before the synthetic publisher exists.
    # Follow this client's confirmed heartbeat recovery before creating a new flight ticket.
    h.until(lambda: h.status[-1].lease_active and h.status[-1].lease_owner == "avoidance-test"
            and h.status[-1].lease_client_instance == h.client_instance
            and h.status[-1].lease_generation)
    h.lease_generation = h.status[-1].lease_generation

    source_ns = 10_000_000_000  # Device uptime, independent of the host clock.

    def publish(x=-.125, imu_x_um=0):
        """Pair a synthetic IMU input with its expected FCU output at the same device stamp."""
        nonlocal source_ns
        source_ns += 25_000_000
        msg = Odometry(child_frame_id="fcu")
        msg.header.frame_id = "odom"
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(source_ns, 1_000_000_000)
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = x, .0625, .95
        msg.pose.pose.orientation.w = 1.
        sent_ns = node.get_clock().now().nanoseconds
        send(msg, imu_x_um)
        return msg, sent_ns

    first, sent_ns = publish(.375, 500_000)
    h.until(lambda: receiver.snapshot().valid and vision and corrected and poses and velocities)
    earlier = receiver.snapshot()
    assert earlier.header == _stamp_ns(first) == _stamp_ns(vision[-1])
    assert corrected[-1] == first and vision[-1].pose.position.x == .5
    second, _ = publish()
    h.until(lambda: receiver.snapshot().header == source_ns and _stamp_ns(vision[-1]) == source_ns
            and status[-1].raw_messages == 2 and corrected[-1] == second)
    latest = receiver.snapshot()
    initial = status[-1]
    assert earlier.session == latest.session and earlier.session and initial.odin_session_id
    assert sent_ns <= earlier.arrival < latest.arrival and earlier.received < latest.received
    assert latest.transform[3] == -.125 and vision[-1].pose.position.x == 0.
    assert (initial.lever_arm_x_m, initial.lever_arm_y_m, initial.lever_arm_z_m) == ORIGIN
    assert initial.final_sample_available and not initial.final_sample_correction_valid
    assert initial.final_sample_odin_session_id == initial.odin_session_id
    assert receiver.match(earlier.header + 1_000_000) == (serialize_message(first), 1., "header")
    assert receiver.match(earlier.arrival) == (serialize_message(first), 0., "arrival_history")

    h.calibration.service_odin_session_id = initial.odin_session_id
    timer = node.create_timer(.025, lambda: publish())
    try:
        response = execute(h, [point(), point(1.5, calibration=False)])
        assert response.accepted, response.message
        h.until(lambda: len(h.starts) == 1)
        timer.cancel()
        h.until(lambda: receiver.snapshot().header == source_ns == _stamp_ns(corrected[-1]))
        captured = receiver.snapshot()
        sample, delta, clock = receiver.match(captured.arrival)
        assert sample == serialize_message(corrected[-1]) and clock == "arrival_history"
        request = SetCorrection.Request(
            valid=True, job_id=h.calibration.job_id, odin_session_id=initial.odin_session_id,
            expected_revision=h.starts[0].expected_extnav_revision, sample_count=1, odom_match_error_ms=delta,
            correction_x_m=.875, correction_y_m=-.0625)
        ack = h.call(apply, request)
        assert ack.accepted and ack.applied and ack.odin_session_id == initial.odin_session_id
        assert ack.revision == initial.revision + 1
        h.until(lambda: status[-1].applied_job_id == request.job_id and status[-1].revision == ack.revision)
        assert status[-1].correction_valid and not status[-1].final_sample_available
        h.finish_calibration(ack=ack)

        # One post-ACK sample has its own frozen source stamp. Auxiliary outputs share host time.
        active, injected = publish()
        h.until(lambda: receiver.snapshot().header == _stamp_ns(vision[-1]) == _stamp_ns(active)
                and _stamp_ns(corrected[-1]) == _stamp_ns(active)
                and poses[-1].pose.position.x == .75 and _stamp_ns(poses[-1]) == _stamp_ns(velocities[-1]))
        after = receiver.snapshot()
        assert after.session == earlier.session and after.transform[3] == -.125
        assert after.arrival >= injected
        position = corrected[-1].pose.pose.position
        assert (position.x, position.y, position.z) == (.75, 0., .95)
        assert vision[-1].pose == poses[-1].pose and vision[-1].pose.position.z == 1.
        control_ns = _stamp_ns(poses[-1])
        assert control_ns >= injected
        timer.reset()
        h.until(lambda: status[-1].final_sample_available and "飞控融合" in h.status[-1].calibration_detail)
        applied = status[-1]
        assert applied.final_sample_correction_valid and applied.final_sample_revision == ack.revision
        assert applied.final_sample_odin_session_id == ack.odin_session_id
        assert applied.final_sample_reference_mode == "tag_world_xy_local_z"
        h.spin(.2)
        assert h.status[-1].position.x == 0. and h.status[-1].waypoint_index == 1
        h.position_x, h.velocity_x = .75, .8
        h.until(lambda: h.status[-1].position.x == .75 and h.status[-1].velocity.x == .8)
        h.spin(.2)
        assert h.status[-1].calibration_active and h.status[-1].waypoint_index == 1
        h.velocity_x = 0.
        h.until(lambda: h.status[-1].waypoint_index == 2 and h.status[-1].target_position.x == 1.5)
        assert not h.status[-1].calibration_active and h.status[-1].velocity.x == 0. and not h.land_calls
        print(dict(driver=connection["session_id"], source_ns=captured.header, arrival_ns=captured.arrival,
                   native_session=captured.session, match=clock, delta_ms=delta, bridge_session=ack.odin_session_id,
                   revision=ack.revision, first_corrected_ns=after.header, control_ns=control_ns,
                   fcu_x=h.status[-1].position.x, waypoint=h.status[-1].waypoint_index))
    finally:
        node.destroy_timer(timer)
