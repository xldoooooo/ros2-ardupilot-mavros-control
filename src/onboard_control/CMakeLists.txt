# 无图形机载控制服务及其纯 C++ PD+DOB 控制库构建配置。
cmake_minimum_required(VERSION 3.16)
project(onboard_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(correction_interfaces REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(guided_interfaces REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(libmavconn REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 仅隔离对照构建可启用分段实验，生产构建没有分段参数。
option(TAG_SEARCH_EXPERIMENT "Build SITL-only stop-and-observe comparison" OFF)
if(TAG_SEARCH_EXPERIMENT)
  add_compile_definitions(TAG_SEARCH_EXPERIMENT)
endif()

add_library(dob_controller
  src/dob_controller.cpp
  src/reference_generator.cpp
  src/path_following.cpp
  src/motion_guard.cpp
  src/line_task_frame.cpp
  src/line_reference.cpp
  src/tag_search.cpp
  src/calibration_run.cpp
  src/calibration_hold.cpp
)
target_include_directories(dob_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(dob_controller Eigen3::Eigen)

add_executable(onboard_control_node
  src/main.cpp
  src/onboard_control_node.cpp
  src/fcu_maintenance.cpp
  src/fcu_reboot.cpp
  src/avoidance_execution.cpp
  src/navigation_frame.cpp
  src/navigation_state.cpp
  src/odin_health.cpp
  src/waypoint_calibration.cpp
  src/calibration_evidence.cpp
  src/tag_search_execution.cpp
  src/line_execution.cpp
  src/line_worker.cpp
  src/control_diagnostics.cpp
  src/tracking_diagnostics.cpp
)
target_include_directories(onboard_control_node PRIVATE include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(onboard_control_node
  correction_interfaces
  geographic_msgs
  geometry_msgs
  guided_interfaces
  mavros_msgs
  libmavconn
  rclcpp
  rcl_interfaces
  nav_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_msgs
  std_msgs
)
target_link_libraries(onboard_control_node dob_controller Eigen3::Eigen nlohmann_json::nlohmann_json)

install(TARGETS dob_controller onboard_control_node
  EXPORT export_onboard_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch deploy DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_line_reference test/test_line_reference.cpp)
  if(TARGET test_line_reference)
    target_link_libraries(test_line_reference dob_controller Eigen3::Eigen)
  endif()
  ament_add_gtest(test_calibration_state test/test_calibration_state.cpp src/calibration_evidence.cpp
    test/test_odin_health.cpp src/odin_health.cpp)
  if(TARGET test_calibration_state)
    ament_target_dependencies(test_calibration_state
      correction_interfaces geometry_msgs nav_msgs rclcpp tf2 tf2_geometry_msgs)
    target_link_libraries(test_calibration_state dob_controller Eigen3::Eigen)
  endif()
  ament_add_gtest(test_navigation_frame
    test/test_navigation_frame.cpp test/test_navigation_state.cpp src/navigation_state.cpp)
  if(TARGET test_navigation_frame)
    target_include_directories(test_navigation_frame PRIVATE include ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(test_navigation_frame dob_controller Eigen3::Eigen nlohmann_json::nlohmann_json)
  endif()
  ament_add_gtest(test_dob_controller test/test_dob_controller.cpp test/test_flight_mission.cpp
    test/test_flight_authority.cpp test/test_flight_output_queue.cpp test/test_fcu_session.cpp
    test/test_local_measurements.cpp test/test_fcu_observations.cpp test/test_fcu_maintenance.cpp)
  if(TARGET test_dob_controller)
    target_include_directories(test_dob_controller PRIVATE include ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(test_dob_controller dob_controller Eigen3::Eigen)
  endif()
  ament_add_gtest(test_reference_generator
    test/test_reference_generator.cpp test/test_reference_state.cpp test/test_waypoint_segment.cpp
    test/test_tag_search.cpp test/test_path_following.cpp test/test_motion_guard.cpp)
  if(TARGET test_reference_generator)
    target_include_directories(test_reference_generator PRIVATE include ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(test_reference_generator dob_controller Eigen3::Eigen)
  endif()
  ament_add_gtest(test_waypoint_arrival_tracker
    test/test_waypoint_arrival_tracker.cpp test/test_waypoint_task.cpp)
  if(TARGET test_waypoint_arrival_tracker)
    target_include_directories(test_waypoint_arrival_tracker PRIVATE include)
    target_link_libraries(test_waypoint_arrival_tracker Eigen3::Eigen)
  endif()
  ament_add_gtest(test_avoidance_trajectory test/test_avoidance_trajectory.cpp)
  if(TARGET test_avoidance_trajectory)
    target_include_directories(test_avoidance_trajectory PRIVATE include ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(test_avoidance_trajectory dob_controller Eigen3::Eigen)
  endif()
endif()

ament_export_include_directories(include)
ament_export_targets(export_onboard_control HAS_LIBRARY_TARGET)
ament_package()
