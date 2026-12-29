"""Explicit offline replay of both valid SDK odometry layouts through the real driver publisher."""
# ruff: noqa: F401,F811  # pytest resolves the imported fixtures by name.
import os
from pathlib import Path
import subprocess
import sys

import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node
from tests.support.extnav import _stamp_ns
from tests.support.odometry_chain import check_odometry_chain, observations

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

// Use the device uptime path and fail if the publisher requests hardware services.
int g_use_host_ros_time = 0;
double get_ptp_smoothed_offset() {throw std::logic_error("unexpected PTP request");}
RosNodeControlInterface * getRosNodeControl() {throw std::logic_error("unexpected device request");}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("offline_odin_packets");
  MultiSensorPublisher publisher(node);
  publisher.configureFcuInstallation(0., {.125, -.0625, .05});
  // Graph discovery in the Python process can precede these three actual DDS matches.
  while (rclcpp::ok() && publisher.odom_highfreq_publisher_->get_subscription_count() < 3) {
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }
  uint64_t stamp;
  int x_um;
  while (std::cin >> stamp >> x_um) {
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


@pytest.mark.parametrize("avoidance_node", [{"waypoint_hold_seconds": .1}], indirect=True)
@pytest.mark.parametrize("calibration_node", ["native_extnav"], indirect=True)
@pytest.mark.parametrize("layout", ["full", "short"])
def test_driver_packets_reach_fusion(packet_sender, observations, layout):
    """Supply only device timestamps and IMU positions. The driver owns all mounting conversion."""
    h, _ = observations
    env = dict(os.environ, ROS_DOMAIN_ID=str(h.node.context.get_domain_id()))
    process = subprocess.Popen([packet_sender, layout], stdin=subprocess.PIPE, text=True, env=env)
    try:
        def send(msg, x_um):
            print(_stamp_ns(msg), x_um, file=process.stdin, flush=True)

        check_odometry_chain(observations, send)
        process.stdin.close()
        assert process.wait(timeout=10) == 0
    finally:
        if process.poll() is None:
            process.terminate()
            process.stdin.close()
            process.wait(timeout=10)
