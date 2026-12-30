"""Explicit offline replay of both valid SDK odometry layouts through the real driver publisher."""
# ruff: noqa: F401,F811  # pytest resolves the imported fixtures by name.
from contextlib import contextmanager
import os
from pathlib import Path
import subprocess
import sys

import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node
from tests.support.extnav import _stamp_ns
from tests.support.odometry_chain import RAW_TOPIC, check_odometry_chain, observations

pytestmark = pytest.mark.integration

# Link just the ROS publisher and its visualization dependency. The device SDK is never started.
CMAKE = """
cmake_minimum_required(VERSION 3.16)
project(odin_packet_replay LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
set(deps rclcpp std_msgs nav_msgs sensor_msgs geometry_msgs visualization_msgs tf2 tf2_ros cv_bridge)
foreach(dep IN LISTS deps)
  find_package(${dep} REQUIRED)
endforeach()
add_executable(replay replay.cpp "${DRIVER}/src/camera_pose_visualization.cpp")
target_compile_features(replay PRIVATE cxx_std_17)
target_compile_definitions(replay PRIVATE ROS2)
target_include_directories(replay PRIVATE "${DRIVER}/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(replay Eigen3::Eigen ${OpenCV_LIBS})
ament_target_dependencies(replay ${deps})
"""

CPP = """
#include "host_sdk_sample.h"

// Only the offset is synthetic. The publisher owns the timestamp conversion.
int g_use_host_ros_time = 0;
static double offset_s = 0.;
double get_ptp_smoothed_offset() {
  if (g_use_host_ros_time != 2) {throw std::logic_error("unexpected PTP request");}
  return offset_s;
}
RosNodeControlInterface * getRosNodeControl() {throw std::logic_error("unexpected device request");}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("offline_odin_packets");
  MultiSensorPublisher publisher(node);
  publisher.configureFcuInstallation(0., {.125, -.0625, .05});
  g_use_host_ros_time = std::stoi(argv[2]);
  // Graph discovery in the Python process can precede actual DDS matches.
  const auto readers = std::stoul(argv[3]);
  while (rclcpp::ok() && publisher.odom_highfreq_publisher_->get_subscription_count() < readers) {
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }
  uint64_t stamp;
  int x_um;
  while (std::cin >> stamp >> x_um >> offset_s) {
    auto emit = [&](auto payload) {
      payload.timestamp_ns = stamp;
      payload.pos[0] = x_um;
      payload.pos[2] = 1000000;
      payload.orient[3] = 1000000;
      capture_Image_List_t stream{};
      stream.imageCount = 1;
      stream.imageList[0].pAddr = &payload;
      stream.imageList[0].length = sizeof(payload);
      publisher.publishOdometry(&stream, OdometryType::HIGHFREQ, false, false);
    };
    if (std::string(argv[1]) == "full") {emit(ros_odom_convert_complete_t{});}
    else {emit(ros2_odom_convert_t{});}
  }
  rclcpp::shutdown();
}
"""


@pytest.fixture(scope="module")
def packet_sender(tmp_path_factory):
    """Build once in the test sandbox, with the current checkout's driver headers."""
    root = tmp_path_factory.mktemp("odin_packets")
    driver = Path(__file__).resolve().parents[2] / "drivers/odin/src/odin_ros_driver"
    (root / "CMakeLists.txt").write_text(CMAKE)
    (root / "replay.cpp").write_text(CPP)
    build = root / "build"
    subprocess.run(["cmake", "-S", root, "-B", build, f"-DDRIVER={driver}",
                    f"-DPython3_EXECUTABLE={sys.executable}", "-DCMAKE_BUILD_TYPE=Release"], check=True)
    subprocess.run(["cmake", "--build", build, "--parallel"], check=True)
    return build / "replay"


@contextmanager
def _packets(executable, h, layout, *, mode=0, readers=3):
    """Give the real publisher an isolated domain and close it even on a failed assertion."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(h.node.context.get_domain_id()))
    process = subprocess.Popen([executable, layout, str(mode), str(readers)],
                               stdin=subprocess.PIPE, text=True, env=env)
    try:
        def send(stamp, x_um, offset=0.):
            print(stamp, x_um, offset, file=process.stdin, flush=True)

        yield send
        process.stdin.close()
        assert process.wait(timeout=10) == 0
    finally:
        if process.poll() is None:
            process.terminate()
            process.stdin.close()
            process.wait(timeout=10)


@pytest.mark.parametrize("avoidance_node", [{"waypoint_hold_seconds": .1}], indirect=True)
@pytest.mark.parametrize("calibration_node", ["native_extnav"], indirect=True)
@pytest.mark.parametrize("layout", ["full", "short"])
def test_driver_packets_reach_fusion(packet_sender, observations, layout):
    """Supply only device timestamps and IMU positions. The driver owns all mounting conversion."""
    h, _ = observations
    with _packets(packet_sender, h, layout) as send:
        check_odometry_chain(observations, lambda msg, x_um: send(_stamp_ns(msg), x_um))


@pytest.mark.parametrize("calibration_node", ["native_extnav"], indirect=True)
@pytest.mark.parametrize("layout", ["full", "short"])
@pytest.mark.parametrize("mode,dynamic", [(0, False), (1, False), (2, False), (2, True)],
                         ids=["device", "host", "ptp", "moving-ptp"])
def test_device_order_before_clock_conversion(packet_sender, observations, layout, mode, dynamic):
    """Neither host restamping nor drifting PTP may turn old positions into new samples."""
    from correction_interfaces.msg import ExtnavCorrectionStatus
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    h, receiver = observations
    raw, status = [], []
    h.node.create_subscription(Odometry, RAW_TOPIC, raw.append, qos_profile_sensor_data)
    h.node.create_subscription(ExtnavCorrectionStatus, "/extnav/correction_status", status.append, 10)
    samples = [(10_000_000_000, 0), (10_000_000_000, 130_000), (9_900_000_000, 260_000),
               (9_500_000_000, 390_000), (10_010_000_000, 10_000)]
    with _packets(packet_sender, h, layout, mode=mode, readers=4) as send:
        h.until(lambda: status and h.node.count_publishers(RAW_TOPIC) == 1)
        before = h.node.get_clock().now().nanoseconds
        observed = []
        for index, (stamp, x_um) in enumerate(samples):
            offset = -10.00001 if dynamic and index else -10.
            send(stamp, 125_000 + x_um, offset)
            if not index:
                h.until(lambda: raw and receiver.snapshot().valid)
                initial = receiver.snapshot()
            h.spin(.19)
            observed.append(receiver.snapshot().transform[3])

        h.until(lambda: receiver.snapshot().valid and receiver.snapshot().transform[3] == pytest.approx(.01)
                and raw[-1].pose.pose.position.x == pytest.approx(.01))
        after = h.node.get_clock().now().nanoseconds
        h.until(lambda: _stamp_ns(status[-1]) > after and status[-1].raw_messages >= 2)
        headers = [_stamp_ns(msg) for msg in raw]
        print("Odin", layout, mode, dynamic, headers, observed, status[-1].raw_messages)
        assert status[-1].raw_messages == 2
        assert status[-1].odin_session_id
        assert {s.odin_session_id for s in status if s.odin_available} == {status[-1].odin_session_id}
        assert [msg.pose.pose.position.x for msg in raw] == pytest.approx([0., .01])
        assert observed == pytest.approx([0., 0., 0., 0., .01])
        assert not receiver.faults() and receiver.snapshot().session == initial.session
        assert [initial.header, receiver.snapshot().header] == headers
        if mode == 1:
            assert before <= headers[0] < headers[1] <= after
        else:
            assert headers == [samples[0][0] + (10_000_000_000 if mode else 0),
                               samples[-1][0] - (int(offset * 1e9) if mode else 0)]
