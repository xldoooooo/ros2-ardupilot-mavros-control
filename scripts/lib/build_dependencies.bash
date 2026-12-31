#!/usr/bin/env bash
# Build selections and Ubuntu development dependencies shared by the existing launchers.

# Keep the original order for each entry, including the standalone planner's two builds.
readonly -a INTERFACE_PACKAGES=(guided_interfaces correction_interfaces)
readonly -a ONBOARD_BUILD_PACKAGES=(
  "${INTERFACE_PACKAGES[@]}" correction_native onboard_control correction_service avoidance_bridge
)
readonly -a GROUND_BUILD_PACKAGES=(
  "${INTERFACE_PACKAGES[@]}" guided_sim correction_native correction_service
)
readonly -a PLANNER_BUILD_PACKAGES=(path_searching path_planning)
readonly -a BRIDGE_PACKAGES=("${INTERFACE_PACKAGES[@]}" avoidance_bridge)
readonly -a AVOIDANCE_BUILD_PACKAGES=("${BRIDGE_PACKAGES[@]}" onboard_control guided_sim)

# The original onboard deps-check includes driver, correction and media prerequisites.
readonly -a ONBOARD_ROS_PACKAGES=(
  ament_cmake ament_cmake_gtest ament_cmake_pytest ament_index_cpp ament_index_python
  builtin_interfaces cv_bridge eigen3_cmake_module geographic_msgs geometry_msgs image_transport
  launch launch_ros mavros_msgs libmavconn message_filters nav_msgs pcl_conversions rclcpp
  rosidl_default_generators rosidl_default_runtime sensor_msgs std_msgs tf2 tf2_geometry_msgs
  tf2_ros visualization_msgs
)
# The station builds interfaces, model/TF helpers and calibration, without sensor drivers.
readonly -a GROUND_ROS_PACKAGES=(
  ament_cmake ament_cmake_python ament_index_python builtin_interfaces geographic_msgs
  geometry_msgs launch launch_ros nav_msgs rcl_interfaces rclcpp rclpy
  rosidl_default_generators rosidl_default_runtime sensor_msgs std_msgs
  tf2_geometry_msgs tf2_ros visualization_msgs
)
# The flight controller and MAVROS run only in the private Jazzy workspace.
readonly -a SITL_ROS_PACKAGES=(ament_cmake_gtest libmavconn mavros mavros_extras mavros_msgs tf2 tf2_msgs)

# Native controller libraries declared by src/onboard_control/package.xml.
readonly -a CONTROL_BUILD_APT_PACKAGES=(libeigen3-dev nlohmann-json3-dev)
# Native Odin ingress, OpenCV AprilTag and Python bindings for correction_service.
readonly -a CORRECTION_BUILD_APT_PACKAGES=(pybind11-dev "ros-${ROS_DISTRO:-jazzy}-pybind11-vendor")

# Install only missing development packages; leave existing versions and services alone.
build_ensure_apt_packages() {
  local package status
  local -a missing_packages=() root_command=()
  for package in "$@"; do
    status="$(dpkg-query -W -f='${Status}' "${package}" 2>/dev/null)" || status=""
    [[ "${status}" == "install ok installed" ]] || missing_packages+=("${package}")
  done
  ((${#missing_packages[@]})) || return 0

  printf '[build-deps] Installing missing packages: %s\n' "${missing_packages[*]}"
  if ((EUID != 0)); then
    root_command=(sudo)
  fi
  "${root_command[@]}" apt-get update || return 1
  "${root_command[@]}" apt-get install -y --no-upgrade "${missing_packages[@]}"
}

# Install the shared controller build dependencies.
build_ensure_control_dependencies() {
  build_ensure_apt_packages "${CONTROL_BUILD_APT_PACKAGES[@]}"
}

# Keep native correction dependencies available at every correction build entry.
build_ensure_correction_dependencies() {
  build_ensure_apt_packages "${CORRECTION_BUILD_APT_PACKAGES[@]}"
}
