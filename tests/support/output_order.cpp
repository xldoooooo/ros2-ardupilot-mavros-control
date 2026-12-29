/** @file output_order.cpp
 * @brief Observe selected native RCL calls in the isolated onboard fixture only.
 * The test supplies an append-only trace fd. No messages or return codes are changed.
 */
#include <rcl/rcl.h>
#include <correction_interfaces/srv/set_calibration_owner.hpp>
#include <guided_interfaces/msg/command_result.hpp>
#include <guided_interfaces/msg/video_capture.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <nav_msgs/msg/path.hpp>

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <string_view>

namespace
{
/** The test passes the descriptor only to the C++ executable using the fixture's prefixes. */
int trace_fd()
{
  const char * fd = std::getenv("ONBOARD_TEST_OUTPUT_FD");
  const char * scope = std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE");
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  if (!fd || !scope || !domain || std::string_view(scope) != "LOCALHOST" ||
    std::atoi(domain) < 150 || std::atoi(domain) > 159)
  {
    return -1;
  }
  return std::atoi(fd);
}

/** Identify the actual ticket at publish time, before the mission can advance. */
bool publication(int fd, std::string_view topic, const void * message)
{
  if (topic == "/avoidance_executor_double_video/capture") {
    const auto & m = *static_cast<const guided_interfaces::msg::VideoCapture *>(message);
    dprintf(fd, "capture %s#%" PRIu64 " wp=%u seq=%" PRIu64 "\n",
      m.source_id.c_str(), m.mission_sequence, m.waypoint_index, m.sequence);
  } else if (topic == "/avoidance_executor_double_onboard/command_result") {
    const auto & m = *static_cast<const guided_interfaces::msg::CommandResult *>(message);
    dprintf(fd, "result %s#%" PRIu64 " %s status=%u final=%d wp=%u/%u\n",
      m.source_id.c_str(), m.sequence, m.command.c_str(), static_cast<unsigned>(m.status),
      m.final, m.waypoint_index, m.waypoint_count);
  } else if (topic == "/avoidance_executor_double_onboard/avoidance_path") {
    const auto & path = *static_cast<const nav_msgs::msg::Path *>(message);
    dprintf(fd, "path %zu\n", path.poses.size());
  } else if (topic == "/avoidance_executor_double_mavros/setpoint_raw/attitude") {
    dprintf(fd, "attitude\n");
  } else {
    return false;
  }
  return true;
}

/** Record request submission separately from the order in which service doubles answer. */
bool submission(int fd, std::string_view service, const void * request)
{
  if (service == "/avoidance_executor_double_mavros/set_mode") {
    const auto & m = *static_cast<const mavros_msgs::srv::SetMode::Request *>(request);
    dprintf(fd, "mode %s\n", m.custom_mode.c_str());
  } else if (service == "/correction_service/set_calibration_owner") {
    using Owner = correction_interfaces::srv::SetCalibrationOwner::Request;
    const auto & m = *static_cast<const Owner *>(request);
    dprintf(fd, "%s %s\n", m.acquire ? "claim" : "release", m.source_id.c_str());
  } else if (service == "/correction_service/clear_window") {
    dprintf(fd, "clear\n");
  } else if (service == "/correction_service/start") {
    dprintf(fd, "start\n");
  } else if (service == "/correction_service/stop") {
    dprintf(fd, "stop\n");
  } else {
    return false;
  }
  return true;
}
}  // namespace

extern "C" rcl_ret_t rcl_publish(
  const rcl_publisher_t * publisher, const void * message, rmw_publisher_allocation_t * allocation)
{
  static const auto send = reinterpret_cast<decltype(&rcl_publish)>(dlsym(RTLD_NEXT, "rcl_publish"));
  static const int fd = trace_fd();
  const char * topic = fd >= 3 ? rcl_publisher_get_topic_name(publisher) : nullptr;
  const bool observed = topic && publication(fd, topic, message);
  const auto rc = send(publisher, message, allocation);
  if (observed) {dprintf(fd, "return %d\n", rc);}
  return rc;
}

extern "C" rcl_ret_t rcl_send_request(
  const rcl_client_t * client, const void * request, int64_t * sequence_number)
{
  static const auto send = reinterpret_cast<decltype(&rcl_send_request)>(
    dlsym(RTLD_NEXT, "rcl_send_request"));
  static const int fd = trace_fd();
  const char * service = fd >= 3 ? rcl_client_get_service_name(client) : nullptr;
  const bool observed = service && submission(fd, service, request);
  const auto rc = send(client, request, sequence_number);
  if (observed) {dprintf(fd, "return %d\n", rc);}
  return rc;
}
