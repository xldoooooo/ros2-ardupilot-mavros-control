/** @file fcu_maintenance.cpp
 * @brief Adapt FCU maintenance decisions to MAVROS calls, status and command results.
 */
#include "onboard_control/onboard_control_node.hpp"

#include <sstream>

#include <mavros_msgs/mavlink_convert.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>

namespace onboard_control
{
namespace
{
// Each unanswered maintenance RPC can wait a full automatic configuration retry period.
constexpr auto kMaintenanceReplyTimeout = std::chrono::seconds(5);

/** Preserve exact integer/double pairing, including partial MAVROS cache reads. */
std::optional<ThrustParameters<>::Values> decode_parameters(
  const rcl_interfaces::srv::GetParameters::Response::SharedPtr & response)
{
  using Type = rcl_interfaces::msg::ParameterType;
  if (!response || response->values.size() != 2U ||
    response->values[0].type != Type::PARAMETER_INTEGER ||
    response->values[1].type != Type::PARAMETER_DOUBLE)
  {
    return std::nullopt;
  }
  return ThrustParameters<>::Values{
    response->values[0].integer_value, response->values[1].double_value};
}
}  // namespace

/** A manual caller may attach to the existing automatic setup. */
void OnboardControlNode::configure_message_rates(
  const CommandIdentity & command, FlightCommand::Response & response)
{
  if (!fcu_.state().connected || !message_interval_client_->service_is_ready()) {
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

/** Remove a lost transport request and close every ticket waiting for this FCU session. */
void OnboardControlNode::stop_message_rates(const std::string & reason, const bool reset_session)
{
  if (interval_call_) {
    message_interval_client_->remove_pending_request(interval_call_->id);
    interval_call_.reset();
  }
  const auto tickets = reset_session ? message_intervals_.reset() : message_intervals_.abort();
  for (const auto & ticket : tickets) {
    publish_result(ticket, guided_interfaces::msg::CommandResult::STATUS_FAILED, true, reason);
  }
  if (!reset_session) {set_status_message(reason, StatusLogLevel::kWarn);}
}

/** A missing response ends the attempt without postponing the existing automatic retry clock. */
void OnboardControlNode::maintain_message_rates(SteadyTime now)
{
  if (interval_call_ && now - interval_call_->sent >= kMaintenanceReplyTimeout) {
    stop_message_rates("飞控消息频率配置应答超时，结果未确认", false);
  }
  if (fcu_.state().connected && message_intervals_.start_automatic(
      now, [this] {return message_interval_client_->service_is_ready();}))
  {
    send_message_rate(MessageIntervals::first());
  }
}

/** Serialize the required chain. Its last ACK also triggers one optional feedback request. */
void OnboardControlNode::send_message_rate(MessageIntervals::Interval stream)
{
  using Service = mavros_msgs::srv::MessageInterval;
  using Action = MessageIntervals::Action;
  auto request = std::make_shared<Service::Request>();
  request->message_id = stream.id;
  request->message_rate = stream.hz;
  const auto sent = SteadyClock::now();
  auto receive =
    [this, sent, generation = fcu_session_.generation()](rclcpp::Client<Service>::SharedFuture future) {
      std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      if (!interval_call_ || interval_call_->sent != sent) {return;}
      interval_call_.reset();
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
          for (const auto & ticket : step.tickets) {
            publish_result(
              ticket, guided_interfaces::msg::CommandResult::STATUS_FAILED, true, reason.str());
          }
          set_status_message(reason.str(), StatusLogLevel::kWarn);
          return;
        }
        case Action::kComplete:
          for (const auto & ticket : step.tickets) {
            publish_result(
              ticket, guided_interfaces::msg::CommandResult::STATUS_SUCCEEDED, true,
              "飞控已接受 MAVLink 本地位置/姿态/IMU 100 Hz 与电池状态 1 Hz 配置请求");
          }
          set_status_message("MAVLink 遥测消息频率配置请求已被飞控接受");
          auto feedback = std::make_shared<Service::Request>();
          feedback->message_id = step.stream.id;
          feedback->message_rate = step.stream.hz;
          // Optional feedback never gates configuration and no reply is consumed.
          try {
            const auto handle = message_interval_client_->async_send_request(feedback);
            message_interval_client_->remove_pending_request(handle);
          } catch (const std::exception & error) {
            RCLCPP_WARN(get_logger(), "可选推力回读请求失败: %s", error.what());
          }
          return;
      }
    };
  try {
    const auto handle = message_interval_client_->async_send_request(request, receive);
    interval_call_ = MaintenanceCall{handle.request_id, sent};
  } catch (const std::exception & error) {
    stop_message_rates(std::string("发送飞控消息频率请求失败: ") + error.what(), false);
  }
}

/** Commit the controller's accepted value to the existing parameter snapshot. */
bool OnboardControlNode::sync_hover_throttle(double value)
{
  if (!controller_.set_hover_throttle(value)) {return false;}
  controller_parameters_.hover_throttle = value;
  return true;
}

void OnboardControlNode::report_thrust_update(Thrust::Update update, const std::string & name)
{
  using Update = Thrust::Update;
  switch (update) {
    case Update::kNone:
      return;
    case Update::kBadType:
      set_status_message("飞控推力参数事件类型错误: " + name, StatusLogLevel::kWarn);
      return;
    case Update::kWaiting:
      set_status_message(
        "等待 MAVROS 完成飞控参数同步，姿态/推力控制暂未启用", StatusLogLevel::kDebug);
      return;
    case Update::kTimeout:
      set_status_message(
        "MAVROS 参数同步超时，无法读取 GUID_OPTIONS 与 MOT_THST_HOVER", StatusLogLevel::kWarn);
      return;
    case Update::kVerified: {
      std::ostringstream message;
      message << "已确认 GUID_OPTIONS bit 3，并同步 MOT_THST_HOVER="
              << controller_parameters_.hover_throttle;
      set_status_message(message.str());
      return;
    }
    case Update::kBitDisabled:
      set_status_message(
        "GUID_OPTIONS bit 3 未启用：请设置 GUID_OPTIONS=8", StatusLogLevel::kWarn);
      return;
    case Update::kInvalidHover:
      set_status_message(
        "飞控 MOT_THST_HOVER 非法，姿态/推力控制保持禁用", StatusLogLevel::kWarn);
      return;
  }
}

void OnboardControlNode::on_fcu_parameter(const mavros_msgs::msg::ParamEvent & message)
{
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!fcu_.state().connected) {return;}
  Thrust::Value value;
  if (message.value.type == static_cast<std::uint8_t>(rclcpp::ParameterType::PARAMETER_INTEGER)) {
    value = message.value.integer_value;
  } else if (message.value.type == static_cast<std::uint8_t>(rclcpp::ParameterType::PARAMETER_DOUBLE)) {
    value = message.value.double_value;
  }
  const auto update = thrust_parameters_.event(
    message.param_id, value,
    [this](std::string_view name) {fcu_session_.observe_parameter(name);},
    [this](double hover) {return sync_hover_throttle(hover);});
  report_thrust_update(update, message.param_id);
}

// Only startup read requests use the existing MAVROS router; no second serial owner.
// Four rounds within 10 s of connection bound link load; full pull/cache remain fallback.
void OnboardControlNode::request_priority_parameters(const SteadyTime now)
{
  if (!parameter_request_publisher_ || !fcu_.state().connected || fcu_.state().armed || flight_.engaged() ||
    std::chrono::duration<double>(now - fcu_.state().received).count() > state_timeout_seconds_)
  {
    return;
  }
  const auto round = thrust_parameters_.priority(
    now, [this](std::string_view name) {return fcu_session_.needs_event(name);},
    [this] {return parameter_request_publisher_->get_subscription_count() != 0;});
  if (!round) {return;}
  for (const auto * name : round->names) {
    if (!name) {continue;}
    mavlink::common::msg::PARAM_REQUEST_READ request{};
    request.target_system = static_cast<std::uint8_t>(parameter_target_system_);
    request.target_component = static_cast<std::uint8_t>(parameter_target_component_);
    request.param_index = -1;  // Name lookup, not an index in the full parameter table.
    mavlink::set_string(request.param_id, name);
    mavlink::mavlink_message_t frame{};
    mavlink::MsgMap map(frame);
    request.serialize(map);
    // Independent source 255/190 and sequence; never share MAVROS 1/191's sequence.
    // Unsigned reads use the normal full-table fallback if a signed link rejects them.
    mavlink::mavlink_status_t encoding_status{};
    encoding_status.current_tx_seq = priority_parameter_sequence_;
    mavlink::mavlink_finalize_message_buffer(
      &frame, 255, 190, &encoding_status, request.MIN_LENGTH, request.LENGTH, request.CRC_EXTRA);
    priority_parameter_sequence_ = encoding_status.current_tx_seq;
    mavros_msgs::msg::Mavlink message;
    if (mavros_msgs::mavlink::convert(frame, message)) {
      parameter_request_publisher_->publish(message);
    }
  }
  RCLCPP_INFO(get_logger(), "已优先请求必要飞控参数，第 %u/4 轮（保留整表同步回退）",
    round->number);
}

/** Remove even a permanently unanswered read. A queued callback checks the dispatch time. */
void OnboardControlNode::cancel_parameter_read()
{
  if (!parameter_call_) {return;}
  fcu_parameter_client_->remove_pending_request(parameter_call_->id);
  parameter_call_.reset();
  thrust_parameters_.cancel_check();
}

/** Keep the wire order: targeted requests, one table pull, then a periodic cache read. */
void OnboardControlNode::maintain_parameters(SteadyTime now)
{
  request_priority_parameters(now);
  if (!fcu_.state().connected) {return;}
  if (parameter_call_ && now - parameter_call_->sent >= kMaintenanceReplyTimeout) {
    cancel_parameter_read();
    RCLCPP_WARN(get_logger(), "飞控参数缓存读取超时，重新查询");
  }
  if (thrust_parameters_.pull([this] {
      if (!fcu_parameter_pull_client_->service_is_ready()) {return false;}
      auto request = std::make_shared<mavros_msgs::srv::ParamPull::Request>();
      request->force_pull = fcu_session_.recovering();
      // Readiness comes from events and typed cache values, never the table pull ACK.
      try {
        const auto handle = fcu_parameter_pull_client_->async_send_request(request);
        fcu_parameter_pull_client_->remove_pending_request(handle);
      } catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "飞控整表同步请求失败: %s", error.what());
        return false;
      }
      return true;
    }))
  {
    RCLCPP_INFO(get_logger(), "已请求提前同步飞控参数，等待必要参数校验");
  }
  const auto revision = thrust_parameters_.start_check(
    now, fcu_parameter_check_initial_delay_seconds_,
    [this] {return fcu_parameter_client_->service_is_ready();});
  if (!revision) {return;}
  using Service = rcl_interfaces::srv::GetParameters;
  auto request = std::make_shared<Service::Request>();
  request->names = {Thrust::kOptions, Thrust::kHover};
  const auto sent = SteadyClock::now();
  auto receive =
    [this, sent, revision = *revision](rclcpp::Client<Service>::SharedFuture future) {
      std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      if (!parameter_call_ || parameter_call_->sent != sent) {return;}
      parameter_call_.reset();
      try {
        report_thrust_update(thrust_parameters_.complete_check(
          revision, fcu_.state().connected, [&future] {return future.get();}, decode_parameters,
          [this](double hover) {return sync_hover_throttle(hover);}));
      } catch (const std::exception & error) {
        if (!thrust_parameters_.verified()) {
          set_status_message(
            std::string("读取飞控推力参数失败: ") + error.what(), StatusLogLevel::kWarn);
        }
      }
    };
  try {
    const auto handle = fcu_parameter_client_->async_send_request(request, receive);
    parameter_call_ = MaintenanceCall{handle.request_id, sent};
  } catch (const std::exception & error) {
    thrust_parameters_.cancel_check();
    RCLCPP_WARN(get_logger(), "飞控参数缓存查询发送失败: %s", error.what());
  }
}

void OnboardControlNode::on_global_origin(
  const geographic_msgs::msg::GeoPointStamped::SharedPtr message)
{
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  origin_confirmation_.observe(message->position, fcu_.state().connected, fcu_.state().received == SteadyTime{});
  fcu_session_.observe_origin(message->position, Origin::matches);
}

void OnboardControlNode::on_set_gps_origin(
  const std::shared_ptr<SetGpsOrigin::Request> request,
  std::shared_ptr<SetGpsOrigin::Response> response)
{
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  std::string reason;
  // A guarded origin queues without writing. Its tick rechecks authority, ground and height.
  const auto height = origin_height();
  if (!authorize_command(
      request->stamp, {request->source_id, request->sequence, request->ttl_ms, request->lease_generation},
      reason, height.guarded()))
  {
    response->message = reason;
    return;
  }
  if (navigation_.switch_pending()) {
    response->message = "定位切换期间不能设置 GPS 原点";
    return;
  }
  const auto decision = origin_confirmation_.request(
    {request->source_id, request->sequence, "set_gp_origin", authority_.generation()}, request->origin,
    height, fcu_.state().armed, [this] {return origin_publisher_->get_subscription_count() != 0U;});
  apply_origin_decision(decision);
  response->message = decision.action == Origin::Action::kWrite ? status_message_ : decision.message;
  response->accepted = decision.action != Origin::Action::kReject;
}

/** Ask for fresh authority and ground evidence only when the guarded transaction reaches that gate. */
void OnboardControlNode::origin_tick(SteadyTime now)
{
  apply_origin_decision(origin_confirmation_.tick(
    now, origin_height(), fcu_.state().armed, fcu_session_.active(),
    [this](const CommandIdentity & command) {
      return authority_.controls(command.source, command.lease_generation);
    },
    [this, now] {return fresh_on_ground(now);}));
}

void OnboardControlNode::apply_origin_decision(const Origin::Decision & decision)
{
  using Action = Origin::Action;
  using Result = guided_interfaces::msg::CommandResult;
  switch (decision.action) {
    case Action::kWait:
    case Action::kReject:
      return;
    case Action::kQueued:
      publish_result(decision.command, Result::STATUS_RUNNING, false, decision.message);
      return;
    case Action::kWrite:
      publish_requested_origin(decision.command, *decision.write);
      return;
    case Action::kSucceeded:
      set_status_message(decision.message);
      publish_result(decision.command, Result::STATUS_SUCCEEDED, true, decision.message);
      return;
    case Action::kFailed:
      publish_result(decision.command, Result::STATUS_FAILED, true, decision.message);
      set_status_message(decision.message, StatusLogLevel::kWarn);
      return;
  }
}

void OnboardControlNode::publish_requested_origin(
  const CommandIdentity & command, const geographic_msgs::msg::GeoPoint & origin)
{
  geographic_msgs::msg::GeoPointStamped message;
  message.header.frame_id = "map";
  message.position = origin;
  for (int attempt = 0; attempt < 5; ++attempt) {
    message.header.stamp = get_clock()->now();
    origin_publisher_->publish(message);
  }
  // MAVROS 重启后可能没有原点缓存；相同原点写入不保证触发飞控再次广播。
  // 复用现有只读 message 49 请求，仍由 on_global_origin 的真实回读确认成功。
  if (reboot_client_->service_is_ready()) {
    query_reboot_origin();
  }
  std::ostringstream stream;
  stream << "GPS 原点请求已发布，等待飞控回读确认 (lat=" << origin.latitude
         << ", lon=" << origin.longitude << ", alt=" << origin.altitude << ")";
  set_status_message(stream.str());
  publish_result(
    command, guided_interfaces::msg::CommandResult::STATUS_RUNNING, false,
    stream.str());
}
}  // namespace onboard_control
