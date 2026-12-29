/** @file fcu_maintenance.cpp
 * @brief Adapt FCU maintenance decisions to MAVROS calls, status and command results.
 */
#include "onboard_control/onboard_control_node.hpp"

#include <sstream>

namespace onboard_control
{
/** A manual caller may attach to the existing automatic setup. */
void OnboardControlNode::configure_message_rates(
  const CommandIdentity & command, FlightCommand::Response & response)
{
  if (!fcu_connected_ || !message_interval_client_->service_is_ready()) {
    response.message = "MAVROS 消息频率服务尚未就绪";
    return;
  }
  const auto admission = message_intervals_.request(command);
  if (admission == MessageIntervals::Admission::kConfigured) {
    publish_result(
      command, guided_interfaces::msg::CommandResult::STATUS_SUCCEEDED, true,
      "MAVLink 本地位置/姿态/IMU/电池状态消息频率已经就绪");
    response.message = "消息频率已经配置";
  } else {
    publish_result(
      command, guided_interfaces::msg::CommandResult::STATUS_RUNNING, false,
      "机载端正在配置 MAVLink 消息频率");
    if (admission == MessageIntervals::Admission::kJoin) {
      response.message = "消息频率配置已在执行";
    } else {
      send_message_rate(MessageIntervals::first());
      response.message = "消息频率配置已启动";
    }
  }
  response.accepted = true;
}

/** Serialize the required chain. Its last ACK also triggers one optional feedback request. */
void OnboardControlNode::send_message_rate(MessageIntervals::Interval stream)
{
  using Service = mavros_msgs::srv::MessageInterval;
  using Action = MessageIntervals::Action;
  auto request = std::make_shared<Service::Request>();
  request->message_id = stream.id;
  request->message_rate = stream.hz;
  message_interval_client_->async_send_request(
    request, [this, generation = fcu_session_.generation()](rclcpp::Client<Service>::SharedFuture future) {
      std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      const auto step = message_intervals_.acknowledge(
        generation, fcu_session_.generation(), [&future] {
          try {
            const auto response = future.get();
            return response && response->success;
          } catch (const std::exception &) {
            return false;
          }
        });
      switch (step.action) {
        case Action::kIgnore:
          return;
        case Action::kSend:
          send_message_rate(step.stream);
          return;
        case Action::kRejected: {
          std::ostringstream reason;
          reason << "飞控拒绝消息 " << step.stream.id << " 的频率配置";
          if (step.ticket) {
            publish_result(
              *step.ticket, guided_interfaces::msg::CommandResult::STATUS_FAILED, true, reason.str());
          }
          set_status_message(reason.str(), StatusLogLevel::kWarn);
          return;
        }
        case Action::kComplete:
          if (step.ticket) {
            publish_result(
              *step.ticket, guided_interfaces::msg::CommandResult::STATUS_SUCCEEDED, true,
              "飞控已接受 MAVLink 本地位置/姿态/IMU 100 Hz 与电池状态 1 Hz 配置请求");
          }
          set_status_message("MAVLink 遥测消息频率配置请求已被飞控接受");
          auto feedback = std::make_shared<Service::Request>();
          feedback->message_id = step.stream.id;
          feedback->message_rate = step.stream.hz;
          message_interval_client_->async_send_request(feedback);
          return;
      }
    });
}
}  // namespace onboard_control
