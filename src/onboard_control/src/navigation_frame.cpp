/** @file navigation_frame.cpp
 * @brief Observe Odin localization, adapt immutable map missions, and guard mode restarts.
 */
#include "onboard_control/onboard_control_node.hpp"

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <cstdlib>
#include <cerrno>
#include <mavconn/mavlink_dialect.hpp>

extern char ** environ;

namespace onboard_control
{
namespace
{
// Odin status is 2 Hz; extnav status has the same cadence, independent of FCU telemetry.
constexpr double kExtnavStatusTimeout = 3.0;
// A dispatched systemd worker has its own startup checks and a 90 s driver confirmation period.
constexpr auto kSwitchHandoffTimeout = std::chrono::seconds(120);

/** Match the restart script's atomic failure marker without creating another ROS participant. */
std::string switch_result_path()
{
  const char * path = std::getenv("NAVIGATION_SWITCH_RESULT_FILE");
  return path ? path : "/tmp/ros2_ardupilot_navigation_switch.result";
}

/** Convert an Eigen point to an existing message field without changing its frame. */
template<typename Point>
void write_vector(Point & point, const Eigen::Vector3d & value)
{
  point.x = value.x(); point.y = value.y(); point.z = value.z();
}

/** Use the same extnav translation for jump checks and task coordinate conversion. */
NavigationState::Origin local_origin(const std::optional<CalibrationEvidence::Extnav> & extnav)
{
  if (!extnav) {return std::nullopt;}
  return Eigen::Vector3d(extnav->lever_arm_x_m, extnav->lever_arm_y_m, extnav->lever_arm_z_m);
}
}  // namespace

/** Create navigation observations, restart service and correction limits. */
void OnboardControlNode::initialize_navigation()
{
  navigation_switch_script_ = declare_parameter<std::string>("navigation_switch_script", "");
  const NavigationState::Limits limits{
    declare_parameter<double>("navigation_status_timeout_seconds", 3.0),
    declare_parameter<double>("navigation_tf_timeout_seconds", 5.0),
    declare_parameter<double>("navigation_max_jump_m", 2.0),
    declare_parameter<double>("navigation_max_jump_degrees", 45.0) * std::acos(-1.0) / 180.0};
  navigation_hold_timeout_ = declare_parameter<double>("navigation_hold_timeout_seconds", 15.0);
  navigation_retarget_distance_ = declare_parameter<double>("navigation_retarget_distance_m", 0.05);
  navigation_retarget_yaw_ = declare_parameter<double>("navigation_retarget_degrees", 2.0) * std::acos(-1.0) / 180.0;
  navigation_retarget_interval_ = declare_parameter<double>("navigation_retarget_interval_seconds", 1.0);
  navigation_retarget_blend_ = declare_parameter<double>("navigation_retarget_blend_seconds", 1.0);
  for (double value : {limits.status_timeout, limits.tf_timeout, limits.max_jump_m,
    limits.max_jump_rad, navigation_hold_timeout_, navigation_retarget_distance_,
    navigation_retarget_yaw_, navigation_retarget_interval_, navigation_retarget_blend_})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("navigation timeouts and correction limits must be finite and positive");
    }
  }
  navigation_ = NavigationState(limits);
  if (declare_parameter("require_odin", false)) {
    // Observe the bridge's source-stamped output without adding a reliable reader.
    vision_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      mavros_prefix_ + "/vision_pose/pose", rclcpp::SensorDataQoS().keep_last(1),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        const auto entered = SteadyClock::now();
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        odin_health_.observe_vision(*message, entered, calibration_evidence_.samples(), pose_timeout_seconds_);
      }, telemetry_subscription_options_);
    fcu_health_subscription_ = create_subscription<mavros_msgs::msg::SysStatus>(
      mavros_prefix_ + "/sys_status", rclcpp::SensorDataQoS().keep_last(1),
      [this](mavros_msgs::msg::SysStatus::ConstSharedPtr message) {
        using Sensor = mavlink::common::MAV_SYS_STATUS_SENSOR;
        const auto entered = SteadyClock::now();
        // Absent or disabled sensors are not negative observations.
        const auto faults = message->sensors_present & message->sensors_enabled & ~message->sensors_health;
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        odin_health_.observe_fcu(entered, faults & static_cast<std::uint32_t>(Sensor::VISION_POSITION),
          faults & static_cast<std::uint32_t>(Sensor::AHRS));
      }, telemetry_subscription_options_);
  }
  navigation_status_subscription_ = create_subscription<std_msgs::msg::String>(
    "/odin1/navigation_status", rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&OnboardControlNode::on_navigation_status, this, std::placeholders::_1));
  navigation_tf_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::SensorDataQoS(),
    std::bind(&OnboardControlNode::on_navigation_tf, this, std::placeholders::_1));
  navigation_local_tf_publisher_ = create_publisher<tf2_msgs::msg::TFMessage>(
    "/tf_static", rclcpp::QoS(1).reliable().transient_local());
  navigation_extnav_subscription_ = create_subscription<correction_interfaces::msg::ExtnavCorrectionStatus>(
    "/extnav/correction_status", rclcpp::QoS(10),
    [this](correction_interfaces::msg::ExtnavCorrectionStatus::SharedPtr message) {
      std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      calibration_evidence_.observe(*message);
      if (vision_subscription_) {odin_health_.observe_session(*message, fcu_.last_online_armed());}
      check_fusion_identity();
      navigation_.refresh_transform(local_origin(calibration_evidence_.samples().extnav));
      if (navigation_.frame() == "map" && !message->correction_valid &&
        message->final_sample_reference_mode == "local_identity_origin" &&
        std::isfinite(message->lever_arm_x_m) && std::isfinite(message->lever_arm_y_m) &&
        std::isfinite(message->lever_arm_z_m))
      {
        // Odin owns the real map TF. Give FCU-local previews their own unambiguous frame.
        geometry_msgs::msg::TransformStamped transform;
        const auto stamp = get_clock()->now();
        transform.header.stamp = stamp;
        transform.header.frame_id = "odom";
        transform.child_frame_id = "fcu_local";
        transform.transform.translation.x = -message->lever_arm_x_m;
        transform.transform.translation.y = -message->lever_arm_y_m;
        transform.transform.translation.z = -message->lever_arm_z_m;
        transform.transform.rotation.w = 1.0;
        tf2_msgs::msg::TFMessage tf;
        tf.transforms.push_back(transform);
        const auto & t = transform.transform.translation;
        outputs_->submit(FlightOutputQueue::Kind::Frame, stamp.nanoseconds(),
          [publisher = navigation_local_tf_publisher_, tf = std::move(tf)] {
            publisher->publish(tf);
          }, {t.x, t.y, t.z});
      }
    });
  navigation_mode_service_ = create_service<SetNavigationMode>(
    interface_prefix_ + "/set_navigation_mode",
    std::bind(&OnboardControlNode::on_set_navigation_mode, this, std::placeholders::_1, std::placeholders::_2));
}

/** Track the actual driver mode and connection identity. */
void OnboardControlNode::on_navigation_status(const std_msgs::msg::String::SharedPtr message)
{
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  try {
    // The last accepted identity survives cancellation or a refused LAND, even in IDLE.
    navigation_.observe_status(message->data,
      {fcu_.last_online_armed(), fcu_.landing().airborne,
        flight_.engaged() || flight_.task() != ActiveTask::kNone, !flight_.command().source.empty()});
    navigation_.refresh_transform(local_origin(calibration_evidence_.samples().extnav));
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid Odin navigation status: %s", error.what());
  }
}

/** Accept finite native map transforms and detect discontinuities. */
void OnboardControlNode::on_navigation_tf(const tf2_msgs::msg::TFMessage::SharedPtr message)
{
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  for (const auto & tf : message->transforms) {
    if (tf.header.frame_id != "odom" || tf.child_frame_id != "map") {continue;}
    const auto & q = tf.transform.rotation;
    const auto & p = tf.transform.translation;
    navigation_.observe_transform(
      {{q.w, q.x, q.y, q.z}, {p.x, p.y, p.z}}, measurements_.motion().position,
      local_origin(calibration_evidence_.samples().extnav),
      {fcu_.last_online_armed(), fcu_.landing().airborne, flight_.task() != ActiveTask::kNone});
    // A service may validate a replacement before the next control tick.
    navigation_.refresh_transform(local_origin(calibration_evidence_.samples().extnav));
  }
}

/** Keep a loss of local odometry separate from a lost map transform. */
const char * OnboardControlNode::odin_failure(SteadyTime now, bool admission) const
{
  if (!vision_subscription_) {return nullptr;}
  if (land_latch_ == LandLatch::kOdin) {return land_lock_reason();}
  if (navigation_.identity_changed()) {return "Odin 设备会话或坐标基准已改变";}
  return odin_health_.failure(now, calibration_evidence_.samples(), pose_timeout_seconds_, admission);
}

/** Advisory comparisons run at status frequency and never drive flight decisions. */
void OnboardControlNode::update_odin_warning(SteadyTime now)
{
  if (!vision_subscription_) {return;}
  const bool moving = measurements_.motion().velocity.norm() > waypoint_arrival_speed_tolerance_ ||
    (flight_.uses_attitude_control() &&
    (reference_state_.current().velocity.norm() > waypoint_arrival_speed_tolerance_ ||
    (reference_state_.current().position - measurements_.motion().position).norm() > waypoint_tolerance_));
  auto warning = odin_health_.warning(
    now, calibration_evidence_.samples(), measurements_, moving, pose_timeout_seconds_, waypoint_tolerance_);
  if (!warning && navigation_.driver_silent(now)) {warning = "Odin 驱动状态异常或超时";}
  odin_warning_ = warning;
}

/** Explain whether the selected task frame can currently be used. */
bool OnboardControlNode::navigation_ready(
  const SteadyTime & now, std::string & reason, const bool allow_hold_recovery) const
{
  if (!navigation_.driver_ready(now, reason, allow_hold_recovery)) {return false;}
  if (const auto fault = odin_failure(now, !flight_.engaged())) {reason = fault; return false;}
  if (navigation_.frame() == "odom") {return true;}
  const auto age = [&now](SteadyTime time) {return std::chrono::duration<double>(now - time).count();};
  // TODO(odom-map-tag): compose Tag correction and revalidate map/avoidance before enabling it.
  const auto & extnav = calibration_evidence_.samples().extnav;
  if (!extnav || age(calibration_evidence_.samples().extnav_time) > kExtnavStatusTimeout ||
    extnav->interface_version != "2.0" || !extnav->service_available ||
    !extnav->odin_available || extnav->odin_session_id.empty() ||
    !extnav->final_sample_available || extnav->correction_valid ||
    extnav->final_sample_correction_valid ||
    extnav->final_sample_revision != extnav->revision ||
    extnav->final_sample_odin_session_id != extnav->odin_session_id ||
    extnav->final_sample_reference_mode != "local_identity_origin")
  {
    reason = "map 需要有效的原始 extnav 坐标；本次尚不支持 Odin-Tag 修正"; return false;
  }
  for (double value : {extnav->lever_arm_x_m, extnav->lever_arm_y_m,
    extnav->lever_arm_z_m})
  {
    if (!std::isfinite(value)) {reason = "Odin 外参原点平移无效"; return false;}
  }
  reason = "map 重定位就绪";
  return true;
}

/** Retarget ordinary corrections or brake locally after localization failure. */
void OnboardControlNode::navigation_tick(const SteadyTime & now, const double dt_seconds)
{
  // After an airborne restart this process only observes until a command takes control.
  // An incomplete map must not create a flight task while FCU parameters are still arriving.
  if (!flight_.engaged() && flight_.task() == ActiveTask::kNone) {return;}
  if (flight_.task() != ActiveTask::kLand && !failsafe_land_requested_) {
    if (const auto fault = odin_failure(now, false)) {
      // Local hover and the map brake both require usable position feedback.
      if (fcu_.state().armed && flight_.engaged()) {
        land_latch_ = LandLatch::kOdin;
        trigger_failsafe_land(std::string("Odin 定位保护：") + fault);
      } else {
        fail_active_task(std::string("Odin 定位未就绪：") + fault, false);
      }
      return;
    }
  }
  std::string reason;
  bool ready = navigation_ready(now, reason, true);
  if (ready && navigation_.frame() == "map" && flight_.task() == ActiveTask::kWaypoint &&
    waypoint_task_.has_map_source())
  {
    if (!waypoint_task_.reproject(navigation_.task_to_local())) {
      ready = false;
      reason = "重定位后航点转换到本地系的高度超出 [0.1, 50] 米";
    }
    if (ready && segment_.initialized() && waypoint_task_.current()) {
      const auto target = projected_waypoint_goal();
      if (segment_.accept_retarget(now, target,
          {navigation_retarget_distance_, navigation_retarget_yaw_, navigation_retarget_interval_}))
      {
        waypoint_task_.restart_arrival();
        if (!uses_avoidance(waypoint_task_.strategy())) {
          segment_.join_target(target, navigation_retarget_blend_);
        } else if (waypoint_task_.strategy() == 2) {
          // Continue the previously cleared segment until the new endpoint has its own check.
          // Normal relocalization does not force a stop or repeatedly restart obstacle waits.
          ++avoidance_task_revision_;
          avoidance_pending_.reset();
          avoidance_clear_since_.reset();
          segment_.await_line_check();
        } else {
          // Drop old target identity before any old polynomial can be executed against a new goal.
          const auto wait_started = avoidance_wait_started_;
          const auto brake_start = avoidance_brake_start_;
          const auto brake_acceleration = avoidance_brake_acceleration_;
          reset_avoidance();
          begin_avoidance_wait(now, "map 重定位已更新目标，等待新的规划/通道检查");
          if (wait_started) {
            avoidance_wait_started_ = wait_started;
            avoidance_brake_start_ = brake_start;
            avoidance_brake_acceleration_ = brake_acceleration;
          }
        }
      }
    }
  }
  const bool map_flight = navigation_.needs_protection();
  // Do not restore attitude output on map recovery after a failed LAND handover.
  if (!map_flight || flight_.task() == ActiveTask::kLand || failsafe_land_requested_ ||
    (!fcu_.state().armed && flight_.task() == ActiveTask::kNone)) {return;}
  if (ready && navigation_.holding()) {
    // Recovered observations cancel this timer, never a latched identity/jump fault or LAND.
    navigation_.end_hold();
    if (authority_.active()) {
      enter_hover("地图定位已恢复，保持悬停，等待新指令");
      failsafe_reason_.clear();
    }
  }
  if (!ready && !navigation_.holding()) {
    cancel_active_task("地图定位保护：" + reason);
    if (!fcu_.state().armed) {set_status_message("拒绝飞行：" + reason, StatusLogLevel::kError); return;}
    navigation_.start_hold(now);
    enter_hover("地图定位异常：本地制动悬停，超时后 LAND", Hold::kFailsafe,
      StatusLogLevel::kWarn);
    navigation_brake_start_ = reference_state_.current();
    navigation_brake_start_.velocity = measurements_.motion().velocity;
    failsafe_reason_ = reason;
  }
  if (const auto held = navigation_.hold_seconds(now); held && fcu_.state().armed) {
    const double elapsed = *held;
    auto braking = navigation_brake_start_;
    const double horizontal_speed = navigation_brake_start_.velocity.head<2>().norm();
    const double horizontal_deceleration = reference_generator_parameters_.trapezoidal.max_deceleration_xy;
    const double vertical_deceleration = reference_generator_parameters_.trapezoidal.max_deceleration_z;
    for (int axis = 0; axis < 3; ++axis) {
      const double speed = navigation_brake_start_.velocity[axis];
      const double stopping_time = axis < 2 ? horizontal_speed / horizontal_deceleration : std::abs(speed) / vertical_deceleration;
      const double t = std::min(elapsed, stopping_time);
      const double acceleration = stopping_time > 0.0 ? -speed / stopping_time : 0.0;
      braking.position[axis] += speed * t + 0.5 * acceleration * t * t;
      braking.velocity[axis] = elapsed < stopping_time ? speed + acceleration * t : 0.0;
      braking.acceleration[axis] = elapsed < stopping_time ? acceleration : 0.0;
    }
    reference_state_.follow_brake(braking);
    if (elapsed >= navigation_hold_timeout_) {trigger_failsafe_land("地图定位保护等待超时：" + failsafe_reason_);}
  }
  (void)dt_seconds;
}

/** Expose task coordinates while preserving existing local status fields. */
void OnboardControlNode::fill_navigation_status(guided_interfaces::msg::ControlStatus & message, const SteadyTime & now) const
{
  message.navigation_frame = navigation_.frame();
  message.navigation_map = navigation_.map();
  message.navigation_ready = navigation_ready(now, message.navigation_detail);
  if (message.navigation_ready && odin_warning_) {
    message.navigation_detail = std::string("Odin 告警：") + odin_warning_;
  }
  const auto & transform = navigation_.task_to_local();
  write_vector(message.task_to_local.translation, transform.translation);
  message.task_to_local.rotation.x = transform.rotation.x();
  message.task_to_local.rotation.y = transform.rotation.y();
  message.task_to_local.rotation.z = transform.rotation.z();
  message.task_to_local.rotation.w = transform.rotation.w();
  const auto inverse = transform.inverse();
  write_vector(message.task_position, inverse.point(measurements_.motion().position));
  write_vector(message.task_velocity, inverse.rotation * measurements_.motion().velocity);
  message.task_yaw = inverse.yaw(measurements_.attitude().yaw);
}

/** Wait for our script without blocking flight locks on file reads or process completion. */
void OnboardControlNode::check_navigation_switch()
{
  std::string failure;
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!navigation_.switch_pending()) {return;}
    if (navigation_switch_pid_ > 0) {
      int status = 0;
      const auto done = waitpid(navigation_switch_pid_, &status, WNOHANG);
      if (done == 0 || (done < 0 && errno == EINTR)) {return;}
      navigation_switch_pid_ = 0;
      if (done < 0 || !WIFEXITED(status)) {
        failure = "定位切换脚本异常退出";
      } else if (WEXITSTATUS(status) != 0) {
        failure = "定位切换脚本退出码 " + std::to_string(WEXITSTATUS(status));
      } else {
        navigation_dispatched_ = SteadyClock::now();
      }
    }
    // A zero exit may mean handoff to a separate systemd unit. It is not confirmation.
    if (failure.empty() && SteadyClock::now() - navigation_dispatched_ >= kSwitchHandoffTimeout) {
      failure = "未观察到机载服务重启，切换结果未知，请核实当前定位模式";
    }
  }
  // Only this mutually exclusive callback can clear pending. New switches are still refused.
  std::error_code error;
  const auto path = switch_result_path();
  if (std::filesystem::is_regular_file(path, error)) {
    std::ifstream result(path);
    std::string detail;
    if (std::getline(result, detail) && !detail.empty()) {failure = detail;}
  }
  if (failure.empty()) {return;}
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  navigation_.switch_failed();
  set_status_message("定位切换失败：" + failure, StatusLogLevel::kError);
}

/** Validate ground-only authority before spawning the independent restart worker. */
void OnboardControlNode::on_set_navigation_mode(const std::shared_ptr<SetNavigationMode::Request> request,
  std::shared_ptr<SetNavigationMode::Response> response)
{
  std::lock_guard<std::recursive_mutex> execution_lock(execution_mutex_);
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  std::string reason;
  if (!authorize_command(
      request->stamp, {request->source_id, request->sequence, request->ttl_ms, request->lease_generation}, reason))
  {
    response->message = reason; return;
  }
  if (request->mode != "odom" && request->mode != "map") {response->message = "定位模式必须为 odom 或 map"; return;}
  if (fcu_.state().armed || !fresh_on_ground(SteadyClock::now()) ||
    flight_.task() != ActiveTask::kNone || fcu_session_.active() || origin_confirmation_.active())
  {
    response->message = "仅在落地、解除武装且无任务时允许切换定位模式"; return;
  }
  if (navigation_.switch_pending()) {response->message = "已有定位切换正在执行"; return;}
  if (navigation_switch_script_.empty() || !std::filesystem::is_regular_file(navigation_switch_script_)) {
    response->message = "当前启动入口未配置定位切换脚本"; return;
  }
  std::error_code marker_error;
  std::filesystem::remove(switch_result_path(), marker_error);
  if (marker_error) {response->message = "无法清除上次定位切换结果：" + marker_error.message(); return;}
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "/tmp/ros2_ardupilot_navigation_switch.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
  posix_spawn_file_actions_adddup2(&actions, STDOUT_FILENO, STDERR_FILENO);
  std::vector<std::string> arguments{
    "setsid", "--fork", "--wait", "bash", navigation_switch_script_, request->mode};
  std::vector<char *> argv;
  for (auto & argument : arguments) {argv.push_back(argument.data());}
  argv.push_back(nullptr);
  pid_t pid{};
  const int result = posix_spawnp(&pid, "setsid", &actions, nullptr, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  if (result != 0) {response->message = "无法启动定位切换工作进程：" + std::to_string(result); return;}
  navigation_switch_pid_ = pid;
  navigation_.switch_started();
  response->accepted = true;
  response->message = "正在重启定位模式为 " + request->mode + "，请等待机载服务重新连接";
  set_status_message(response->message);
}
}  // namespace onboard_control
