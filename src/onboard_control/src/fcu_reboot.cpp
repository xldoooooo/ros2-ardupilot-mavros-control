/** @file fcu_reboot.cpp
 * @brief Ground-only FCU reboot and passive boot-clock recovery; never arms or takes off.
 */
#include "onboard_control/onboard_control_node.hpp"

namespace onboard_control
{
namespace
{
constexpr std::uint16_t kRebootCommand = 246;  // MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
}

/** End a pending start before new telemetry can validate an old service callback. */
void OnboardControlNode::invalidate_fcu_session(bool disarming)
{
  fcu_session_.invalidate_session();
  // State may already say armed before the arm ACK. Do not interrupt an actual climb here.
  const bool preparing = guided_request_ || arm_request_ || flight_.awaiting_post_arm_height();
  if (!disarming && flight_.reports_cancellation() && (!fcu_.state().armed || preparing)) {
    cancel_active_task("启动期间飞控会话中断，请确认状态后重新提交任务");
    flight_.idle();
  }
}

void OnboardControlNode::initialize_reboot()
{
  reboot_client_ = create_client<mavros_msgs::srv::CommandLong>(mavros_prefix_ + "/cmd/command");
  boot_clock_subscription_ = create_subscription<mavros_msgs::msg::TimesyncStatus>(
    mavros_prefix_ + "/timesync_status", rclcpp::SensorDataQoS(),
    [this](mavros_msgs::msg::TimesyncStatus::ConstSharedPtr message) {
      observe_fcu_clock(*message);
    });
}

bool OnboardControlNode::fresh_on_ground(const SteadyTime now) const
{
  return fcu_.fresh_on_ground(now, state_timeout_seconds_, Session::kGroundFreshness);
}

/** A navigation worker or pending origin owns the ground maintenance slot. */
void OnboardControlNode::start_fcu_reboot(
  const CommandIdentity & command, std::shared_ptr<FlightCommand::Response> response)
{
  const auto now = SteadyClock::now();
  if (!fresh_on_ground(now) || flight_.task() != ActiveTask::kNone || flight_.engaged() ||
    flight_.mode() != FlightMode::kIdle || origin_confirmation_.active() || navigation_.switch_pending())
  {
    response->message = "拒绝重启：飞控须在线、未解锁、新鲜落地状态、待机且无正在执行的任务";
    return;
  }
  if (!reboot_client_->service_is_ready() || !fcu_session_.clock_fresh(now)) {
    response->message = "拒绝重启：MAVROS 命令服务或飞控启动时钟不可用";
    return;
  }
  fcu_session_.request_reboot(command, now);
  query_reboot_origin();
  response->accepted = true;
  response->message = "已接受飞控重启请求，正在读取原点";
  publish_result(command, guided_interfaces::msg::CommandResult::STATUS_RUNNING, false, response->message);
  set_status_message(response->message);
}

void OnboardControlNode::query_reboot_origin()
{
  // MAVROS need not receive GPS_GLOBAL_ORIGIN spontaneously after a short reboot.
  // Request message 49 explicitly; its ACK alone never confirms the origin.
  auto request = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
  request->command = 512;  // MAV_CMD_REQUEST_MESSAGE
  request->param1 = 49;  // GPS_GLOBAL_ORIGIN
  fcu_session_.record_query();
  const auto handle = reboot_client_->async_send_request(request);
  reboot_client_->remove_pending_request(handle);  // Only the origin topic confirms a readback.
}

/** Recheck the admitting grant after origin preparation, before the irreversible request. */
void OnboardControlNode::send_fcu_reboot()
{
  const auto & command = fcu_session_.command();
  if (!command || !authority_.controls(command->source, command->lease_generation)) {
    finish_reboot(false, "重启发送前控制权已释放、到期或更替，取消重启");
    return;
  }
  const auto generation = fcu_session_.mark_sent();
  auto request = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
  request->command = kRebootCommand;
  request->param1 = 1.0;  // Normal autopilot reboot; no force, bootloader or companion reboot.
  try {
    reboot_client_->async_send_request(request,
      [this, generation](rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedFuture future) {
        std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (!fcu_session_.accepts_ack(generation)) {return;}
        try {
          const auto reply = future.get();
          // A lost ACK is inconclusive: continue observing the FCU clock, never retry reboot.
          if (!reply->success) {
            set_status_message("飞控重启未获成功 ACK，继续等待启动时钟证据（不重发）", StatusLogLevel::kWarn);
          }
        } catch (const std::exception & error) {
          set_status_message(std::string("重启 ACK 异常，继续观察：") + error.what(), StatusLogLevel::kWarn);
        }
      });
  } catch (const std::exception & error) {
    finish_reboot(false, std::string("发送飞控重启失败：") + error.what());
    return;
  }
  const std::string message = "已发送飞控重启指令，等待实际重启和控制链路恢复";
  publish_result(*fcu_session_.command(), guided_interfaces::msg::CommandResult::STATUS_RUNNING, false, message);
  set_status_message(message);
}

void OnboardControlNode::observe_fcu_clock(const mavros_msgs::msg::TimesyncStatus & message)
{
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!fcu_session_.observe_clock(message.remote_timestamp_ns)) {return;}
  set_status_message("飞控重启成功：已检测到飞控启动时钟回退；开始恢复控制链路");
  if (const auto & command = fcu_session_.command()) {
    publish_result(*command, guided_interfaces::msg::CommandResult::STATUS_RUNNING,
      false, "飞控重启成功，等待控制链路恢复");
  }
  // Invalidate all session-dependent evidence, including short reboots that MAVROS
  // never represented as disconnected. Late interval replies cannot advance a new chain.
  const bool was_busy = flight_.task() != ActiveTask::kNone || flight_.engaged();
  invalidate_fcu_session();
  cancel_parameter_read();
  thrust_parameters_.reset(fcu_session_.detected());
  stop_message_rates("飞控已重启，之前的消息频率配置失效", true);
  origin_confirmation_.invalidate();
  fcu_.revoke_ground_after_boot();
  measurements_.invalidate_after_boot();
  fcu_.invalidate_battery();
  if (fcu_.state().armed || was_busy) {
    // A later disarm belongs to the new FCU boot, even if MAVROS never disconnected.
    if (flight_.task() == ActiveTask::kLand) {
      finish_land(guided_interfaces::msg::CommandResult::STATUS_FAILED,
        "飞控重启，重启前的降落结果未知");
    }
    finish_reboot(false, "检测到飞控重启但未处于未解锁待机状态，停止自动恢复");
  }
}

void OnboardControlNode::reboot_tick(const SteadyTime now)
{
  if (!fcu_session_.active()) {return;}
  switch (fcu_session_.action(now, fcu_.state().armed, fresh_on_ground(now))) {
    case Session::Action::kWait:
      return;
    case Session::Action::kAbortArmed:
      finish_reboot(false, "重启恢复期间检测到已解锁，停止自动恢复；请人工检查");
      return;
    case Session::Action::kTimeout:
      finish_reboot(false, fcu_session_.recovering() ?
        "飞控已重启，但控制链路恢复超时（检查原点、定位、参数和消息流）" :
        "飞控重启超时：未观察到启动时钟回退，不能确认重启成功");
      return;
    case Session::Action::kCancelSend:
      finish_reboot(false, "重启发送前飞控/落地状态已变化，取消重启");
      return;
    case Session::Action::kSend:
      send_fcu_reboot();
      return;
    case Session::Action::kCheckRecovery:
      break;
  }
  std::string height_reason;
  if (!origin_confirmation_.height_ready(now, origin_height(), height_reason)) {
    fcu_session_.reset_stability();
    set_status_message("飞控重启恢复中，" + height_reason);
    return;
  }
  if (!origin_confirmation_.observed() && fcu_session_.query_due(now)) {
    query_reboot_origin();
  }
  // Restore only the previously observed FCU origin. Never invent an origin or
  // restore flight tasks. A new gp_origin callback must confirm the value.
  const auto & saved = fcu_session_.saved_origin();
  const bool confirmed = saved ? origin_confirmation_.confirms(*saved) : origin_confirmation_.observed();
  if (saved && !confirmed && fcu_session_.restore_due(now)) {
    geographic_msgs::msg::GeoPointStamped origin;
    origin.header.stamp = get_clock()->now();
    origin.position = *saved;
    origin_publisher_->publish(origin);
    fcu_session_.record_restore(now);
  }
  const Session::RecoveryEvidence evidence{
    fcu_.state().received, fcu_.landing().received, confirmed,
    {measurements_.pose().valid, measurements_.pose().received},
    {measurements_.velocity().valid, measurements_.velocity().received},
    message_intervals_.configured(), thrust_parameters_.verified(), setpoint_conflict_};
  if (fcu_session_.stable(now, evidence, pose_timeout_seconds_)) {
    finish_reboot(true, "控制链路成功恢复：飞控未解锁、已落地，原点回读、定位/速度、推力参数和消息配置均已就绪");
  }
}

/** Retire the sole reboot transaction even when its ACK never arrived. */
void OnboardControlNode::finish_reboot(bool success, const std::string & message)
{
  // Origin queries remove their own handles immediately. Only this reboot can still be pending.
  reboot_client_->prune_pending_requests();
  fcu_session_.finish();
  set_status_message(message, success ? StatusLogLevel::kInfo : StatusLogLevel::kError);
  if (const auto & command = fcu_session_.command()) {
    publish_result(*command, success ? guided_interfaces::msg::CommandResult::STATUS_SUCCEEDED :
      guided_interfaces::msg::CommandResult::STATUS_FAILED, true, message);
  }
}
}  // namespace onboard_control
