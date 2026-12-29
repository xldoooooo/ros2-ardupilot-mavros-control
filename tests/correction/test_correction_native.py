"""Native ingress equivalence, source-clock scheduling and full ROS subscription lifecycle."""

import time

import numpy as np
import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message, deserialize_message
import _correction_native as native

from correction_service.geometry import transform_from_pose
from correction_service.synchronizer import is_apply_time_source_safe


def raw(stamp, x=0.):
    """Build a complete FCU odometry record with distinguishable pose and covariance."""
    message = Odometry()
    message.header.frame_id, message.child_frame_id = 'odom', 'fcu'
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    message.pose.pose.position.x = x
    message.pose.pose.orientation.z, message.pose.pose.orientation.w = .2, .9
    message.twist.twist.linear.x = .3
    message.pose.covariance[0] = .007
    return message


def capture():
    """Create a replay receiver without subscribing to hardware topics."""
    return native.OdometryCapture(4., 20., 30., 5., 'test', lambda: None)


def test_native_late_and_replayed_stamps_do_not_refresh_the_active_sample():
    """Match extnav admission while keeping the calibration window's rollback fault."""
    receiver = capture()
    first = 10_000_000_000
    snapshots = []
    for index, stamp in enumerate((first, first, first-100_000_000, first-500_000_000)):
        receiver.add(serialize_message(raw(stamp, .13*index)), first+index*2_500_000, 1.+index*.0025)
        snapshots.append(receiver.snapshot())
    print("active headers", [(s.header, s.arrival, s.received, s.transform[3]) for s in snapshots])
    for sample in snapshots:
        assert (sample.header, sample.arrival, sample.received, sample.transform[3]) == (first, first, 1., 0.)
    assert receiver.faults() == [('任务 Odin header 时间戳回退', True)]
    assert receiver.match(first) is None and receiver.match(first-500_000_000) is None
    # The next forward sample can start a clean calibration history.
    receiver.add(serialize_message(raw(first+10_000_000, .4)), first+10_000_000, 1.01)
    recovered = receiver.snapshot()
    assert recovered.valid and recovered.session and recovered.session != snapshots[0].session
    assert recovered.transform[3] == .4 and recovered.received == 1.01


def test_native_clock_restart_needs_a_different_stamp_and_a_gap_in_accepted_data():
    """Exactly two seconds remains live. Duplicate traffic cannot extend that boundary."""
    receiver = capture()
    first = 10_000_000_000
    receiver.add(serialize_message(raw(first)), first, 1.)
    session = receiver.snapshot().session
    earlier = first - 2_500_000
    receiver.add(serialize_message(raw(earlier, .3)), first+2_000_000_000, 3.)
    receiver.add(serialize_message(raw(first, .6)), first+2_010_000_000, 3.01)
    assert receiver.snapshot().received == 1.
    assert receiver.snapshot().transform[3] == 0.
    receiver.add(serialize_message(raw(earlier, .9)), first+2_020_000_000, 3.02)
    restarted = receiver.snapshot()
    assert restarted.valid and restarted.session and restarted.session != session
    assert restarted.transform[3] == .9 and restarted.received == 3.02
    faults = receiver.faults()
    assert len(faults) == 1 and "断流" in faults[0][0] and faults[0][1]


@pytest.mark.parametrize('epoch', [0, 1_700_000_000_000_000_000])
def test_native_history_matches_original_time_axis_and_complete_message(epoch):
    """Keep strict same-epoch matching, arrival fallback, tie order and all ROS fields."""
    receiver = capture()
    for index in range(1800):
        stamp = 100_000_000_000 + index*2_500_000
        message = raw(stamp, index*.001)
        arrival = stamp+epoch+1_000_000
        receiver.add(serialize_message(message), arrival, 1.+index*.0025)
    # The first record has expired; equal header distances keep the earlier record.
    cases = [(100_000_000_000, None, None),
             (102_503_750_000, 1001, .25 if epoch else 1.25),
             (104_499_000_000, 1799, .5 if epoch else 1.5),
             (104_600_000_000, None, None)]
    for target, index, expected_delta in cases:
        result = receiver.match(target+epoch)
        if index is None:
            assert result is None
        else:
            data, delta, source = result
            expected = raw(100_000_000_000+index*2_500_000, index*.001)
            assert source == ("arrival_history" if epoch else "header")
            assert delta == expected_delta
            assert serialize_message(expected) == data
            assert deserialize_message(data, Odometry).pose.covariance[0] == .007


@pytest.mark.parametrize("shift", [0, 1, 6])
def test_native_match_does_not_change_clock_as_history_fills(shift):
    """K6: a coincident old header cannot justify a one-second spatial error."""
    receiver = capture()
    results = []
    # 400 Hz at 0.3 m/s, using a synthetic host-clock image on each arrival.
    for index in range(401):
        image = 100_000_000_000 + index * 2_500_000
        stamp = image + shift * 1_000_000_000
        truth = .3 * index * .0025
        receiver.add(serialize_message(raw(stamp, truth)), image, 10. + index*.0025)
        if index < 399:
            continue
        match = receiver.match(image)
        if match is None:
            results.append(None)
            continue
        data, delta, source = match
        x = deserialize_message(data, Odometry).pose.pose.position.x
        results.append((source, delta, round(x-truth, 6)))
    print("K6", shift, results)
    if shift == 1:
        assert results == [None, None]
    else:
        assert results == [("header" if shift == 0 else "arrival_history", 0., 0.)] * 2


def test_native_delayed_header_and_clock_drift_have_distinct_evidence():
    """Allow real transport delay. Keep same-epoch drift and jumps out of arrival fallback."""
    receiver = capture()
    first = 100_000_000_000
    # An image and its odometry have equal source time. The latter arrives 55 ms later.
    data = serialize_message(raw(first))
    receiver.add(data, first+55_000_000, 1.)
    assert receiver.match(first) == (data, 0., "header")
    for index in range(1, 81):
        arrival = first + index*100_000_000
        receiver.add(serialize_message(raw(arrival + index*1_250_000)), arrival, 1.+index*.1)
    assert receiver.match(arrival) is None
    # Outlive the four-second history after a jump. The stream did not restart.
    for index in range(81, 131):
        arrival = first + index*100_000_000
        receiver.add(serialize_message(raw(arrival + 10_000_000_000)), arrival, 1.+index*.1)
    assert receiver.match(arrival) is None
    # A genuine gap creates a new context on the device epoch.
    arrival += 3_000_000_000
    data = serialize_message(raw(10_000_000_000))
    receiver.add(data, arrival, 17.)
    assert receiver.match(arrival) == (data, 0., "arrival_history")


@pytest.mark.parametrize("offset_ns", [5_000_000_000, 5_000_000_001, 6_000_000_000])
def test_native_epoch_boundary_is_independent_of_history_eviction(offset_ns):
    """Check paired stamps on both sides of the clock tolerance before and after eviction."""
    receiver = capture()
    for index in range(2401):
        arrival = 100_000_000_000 + index*2_500_000
        data = serialize_message(raw(arrival+offset_ns))
        receiver.add(data, arrival, 1.+index*.0025)
        if index in (0, 399, 400, 1600, 1601, 2400):
            expected = None if offset_ns == 5_000_000_000 else (data, 0., "arrival_history")
            assert receiver.match(arrival) == expected


def test_native_single_bad_header_does_not_latch_a_foreign_clock():
    """A bad first stamp and a one-packet forward jump both recover without reopening DDS."""
    receiver = capture()
    first = 100_000_000_000
    receiver.add(serialize_message(raw(first-6_000_000_000)), first, 1.)
    now = first + 2_500_000
    data = serialize_message(raw(now))
    receiver.add(data, now, 1.0025)
    assert receiver.match(now) == (data, 0., "header")
    receiver.add(serialize_message(raw(first+10_000_000_000)), first+5_000_000, 1.005)
    receiver.add(serialize_message(raw(first+7_500_000)), first+7_500_000, 1.0075)
    assert not receiver.snapshot().valid
    # As on the bridge, require a gap in accepted data before allowing an earlier clock.
    now = first + 2_007_500_000
    data = serialize_message(raw(now))
    receiver.add(data, now, 3.0075)
    assert receiver.match(now) == (data, 0., "header")


@pytest.mark.parametrize("rollback", [0, 1, 30_000_000, 100_000_000, 250_000_000, 250_000_001])
def test_native_host_rewind_does_not_match_a_previous_pass_through_the_same_time(rollback):
    """Retire rewound arrivals immediately. Only a jump beyond 250 ms faults the local session."""
    receiver = capture()
    host, device, step = 100_000_000_000, 10_000_000_000, 2_500_000
    for i in range(401):
        previous = serialize_message(raw(device+i*step, i*.00075))
        receiver.add(previous, host+i*step, 1.+i*.0025)
    initial = receiver.snapshot()
    arrival = initial.arrival - rollback
    current = serialize_message(raw(device+401*step, 401*.00075))
    receiver.add(current, arrival, 2.0025)
    state = receiver.snapshot()
    restarted = rollback > 250_000_000
    assert state.valid and state.header == device+401*step and state.arrival == arrival
    assert (state.session != initial.session) == restarted
    assert receiver.faults() == ([("主机 ROS 时钟回退", True)] if restarted else [])
    # Exact ties on a non-rewinding clock still use the oldest equally close observation.
    assert receiver.match(arrival) == (current if rollback else previous, 0., "arrival_history")


@pytest.mark.parametrize("repeat", [False, True])
def test_native_host_rewind_discards_history_even_when_source_repeats(repeat):
    """Small repeated clock steps must not revive an old trajectory or advance a duplicate."""
    receiver = capture()
    host, device, step = 100_000_000_000, 10_000_000_000, 2_500_000
    for i in range(401):
        receiver.add(serialize_message(raw(device+i*step, i*.00075)), host+i*step, 1.+i*.0025)
    initial = receiver.snapshot()
    for i in range(1, 4):
        arrival = initial.arrival-i*100_000_000
        header = initial.header if repeat else initial.header+i*step
        packet = serialize_message(raw(header, (400+i)*.00075))
        receiver.add(packet, arrival, 2.+i*.0025)
        assert receiver.match(arrival) == (None if repeat else (packet, 0., "arrival_history"))
        assert receiver.snapshot().received == (initial.received if repeat else 2.+i*.0025)
    current = serialize_message(raw(initial.header+4*step, 404*.00075))
    receiver.add(current, arrival+step, 2.01)
    assert receiver.match(arrival+step) == (current, 0., "arrival_history")
    assert receiver.snapshot().session == initial.session and not receiver.faults()


@pytest.mark.parametrize("rollback", [100_000_000, 250_000_001])
def test_native_host_rewind_does_not_reclassify_a_single_bad_header(rollback):
    """A rejected duplicate clears old history without changing the established clock domain."""
    receiver = capture()
    first = 100_000_000_000
    packet = serialize_message(raw(first))
    receiver.add(packet, first, 1.)
    receiver.add(packet, first-rollback, 1.0025)
    resumed = first-rollback+2_500_000
    receiver.add(serialize_message(raw(first+10_000_000_000)), resumed, 1.005)
    assert receiver.match(resumed) is None
    assert receiver.faults() == ([("主机 ROS 时钟回退", True)] if rollback > 250_000_000 else [])


def test_native_same_epoch_rejection_and_explicit_epoch_fallback():
    """A bad same-epoch header cannot hide behind a close arrival timestamp."""
    receiver = capture()
    image = 100_000_000_000
    receiver.add(serialize_message(raw(image+100_000_000)), image, 1.)
    assert receiver.match(image) is None
    receiver.clear()
    receiver.add(serialize_message(raw(8_000_000_000_000)), image+4_000_000, 1.1)
    data, delta, source = receiver.match(image)
    assert deserialize_message(data, Odometry).header.stamp.sec == 8000
    assert source == "arrival_history" and delta == 4.
    assert is_apply_time_source_safe(source) and is_apply_time_source_safe("header")
    assert not is_apply_time_source_safe("mixed")


def test_native_faults_preserve_last_valid_pose_and_clear_discontinuous_history():
    """Bad frame/pose and time discontinuities must survive the low-rate Python boundary."""
    receiver = capture()
    message = raw(10_000_000_000)
    receiver.add(serialize_message(message), 10_000_000_000, 1.)
    expected = transform_from_pose(np.array((0., 0., 0.)), np.array((0., 0., .2, .9)))
    assert np.allclose(np.array(receiver.snapshot().transform).reshape(4,4), expected, atol=1e-15)
    message.child_frame_id = 'odin_imu'
    receiver.add(serialize_message(message), 10_000_000_001, 1.1)
    assert receiver.faults()[0][1] is True
    assert receiver.snapshot().received == 1.
    message.child_frame_id = 'fcu'
    message.pose.pose.orientation.w = float('nan')
    receiver.add(serialize_message(message), 10_000_000_002, 1.2)
    assert receiver.faults() == [('原始 Odin 位姿无效：四元数无效', False)]
    message = raw(9_000_000_000)
    old_session = receiver.snapshot().session
    receiver.add(serialize_message(message), 11_000_000_000, 1.3)
    assert receiver.faults() == [('任务 Odin header 时间戳回退', True)]
    assert receiver.match(10_000_000_000) is None
    assert receiver.snapshot().session != old_session
    receiver.add(serialize_message(message), 8_000_000_000, 1.4)
    assert receiver.faults() == [('主机 ROS 时钟回退', True)]
    receiver.add(serialize_message(message), 12_000_000_000, 4.)
    assert receiver.faults() == [('任务 Odin 断流 2.600s', True)]


def test_native_capture_clock_and_scheduler_preserve_real_frames():
    """Negotiated-fps mismatch never retimes frames or introduces a second sampling gate."""
    limiter = native.CaptureRateLimiter(10.)
    accepted = []
    for index in range(1200):
        stamp = 100_000_000_000+round(index*1e6/59.94)*1000
        sec, fraction = divmod(stamp, 1_000_000_000)
        ros, age = native.capture_stamp(0x2000, sec, fraction//1000,
                                        stamp+12_000_000, stamp+12_000_000+1_700_000_000_000_000_000)
        assert age == 12_000_000 and ros == stamp+1_700_000_000_000_000_000
        if limiter.accept(stamp):
            accepted.append(stamp)
    assert len(accepted) == 201
    with pytest.raises(RuntimeError, match='CLOCK_MONOTONIC'):
        native.capture_stamp(0, 100, 0, 101_000_000_000, 101_000_000_000)


@pytest.mark.integration
def test_native_subscription_receives_real_dds_and_releases_context():
    """Exercise native ROS reception and on-demand conversion in an isolated domain."""
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data

    context = Context()
    context.init(args=[])
    node = Node('native_capture_test', context=context)
    publisher = node.create_publisher(Odometry, '/native_capture_test/raw', qos_profile_sensor_data)
    receiver = capture()
    try:
        receiver.start('/native_capture_test/raw', '/', context.get_domain_id(), False)
        deadline = time.monotonic()+5.
        while time.monotonic() < deadline and not receiver.snapshot().valid:
            publisher.publish(raw(10_000_000_000, .42))
            time.sleep(.02)
        assert receiver.snapshot().valid
        assert receiver.match(10_000_000_000) is not None
        assert np.array(receiver.snapshot().transform).reshape(4,4)[0,3] == .42
        assert receiver.running
        receiver.close()
        deadline = time.monotonic()+2.
        while publisher.get_subscription_count() and time.monotonic() < deadline:
            time.sleep(.02)
        assert publisher.get_subscription_count() == 0
        # An owner can release before the receiver even enters its first spin.
        for _ in range(12):
            receiver.start('/native_capture_test/raw', '/', context.get_domain_id(), False)
            receiver.close()
            assert not receiver.running
    finally:
        receiver.close()
        receiver.shutdown()
        node.destroy_node()
        context.shutdown()
    assert not receiver.running and not receiver.snapshot().valid
