/** @file waypoint_calibration.cpp
 * @brief Nonblocking Tag arrival actions using the existing calibration and LAND paths.
 */
#include "onboard_control/onboard_control_node.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace onboard_control
{
namespace
{
using Status = correction_interfaces::msg::CorrectionStatus;

// Service/pose observations may miss a few messages, but never reuse an offline history.
constexpr double kCalibrationStatusTimeout = 3.0;
// A yaw mismatch above five degrees cannot certify that FCU fusion has settled.
constexpr double kFusionYawTolerance = 5.0 * 3.14159265358979323846 / 180.0;

/** A successful job permits fusion only after extnav confirms its exact applied sample. */
bool applied_sample_matches(
  const Status & status, const correction_interfaces::msg::ExtnavCorrectionStatus & extnav,
  const std::string & job, std::uint64_t base_revision, const std::string & session)
{
  return status.state == Status::STATE_SUCCEEDED && status.resources_released &&
    status.window_saved && status.extnav_applied &&
    (status.application_state == Status::APPLICATION_APPLIED_ACK ||
    status.application_state == Status::APPLICATION_APPLIED_STATUS) &&
    extnav.correction_valid && extnav.applied_job_id == job &&
    extnav.revision == status.extnav_revision && extnav.revision > base_revision &&
    extnav.final_sample_available && extnav.final_sample_correction_valid &&
    extnav.final_sample_revision == extnav.revision &&
    extnav.final_sample_odin_session_id == session;
}

/** Inspect an asynchronous response without blocking the 100 Hz control thread. */
template<typename Future>
bool ready(const Future & future)
{
  return future.valid() && future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}
}  // namespace

/** Wire passive evidence and the existing transaction services. */
void OnboardControlNode::initialize_calibration()
{
  initialize_tag_search();
  calibration_timeout_seconds_ = declare_parameter("calibration_timeout_seconds", 120.0);
  simulation_calibration_ = declare_parameter("simulation_calibration", false);
  if (!std::isfinite(calibration_timeout_seconds_) || calibration_timeout_seconds_ <= 0.0) {
    throw std::invalid_argument("calibration_timeout_seconds must be positive");
  }
  // Create the subscription at startup, not in the airborne control loop. Retain one sample only.
  calibration_odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
    declare_parameter<std::string>("calibration_odometry_topic", "/odin1/odometry_highfreq"),
    rclcpp::SensorDataQoS().keep_last(1),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
      const auto entered = SteadyClock::now();
      const auto arrival_ns = get_clock()->now().nanoseconds();
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      const auto acquired = SteadyClock::now();
      calibration_odometry_ = std::move(message);
      calibration_odometry_arrival_ns_ = arrival_ns;
      calibration_odometry_time_ = SteadyClock::now();
      record_receive(raw_diagnostic_, info, calibration_odometry_->header.stamp, entered, acquired);
      if (raw_fault_event_ns_ != 0 && !post_fault_raw_) {post_fault_raw_ = raw_diagnostic_;}
    }, telemetry_subscription_options_);
  calibration_owner_client_ = create_client<CalibrationOwner>("/correction_service/set_calibration_owner");
  calibration_clear_client_ = create_client<CalibrationClear>("/correction_service/clear_window");
  calibration_start_client_ = create_client<CalibrationStart>("/correction_service/start");
  calibration_stop_client_ = create_client<CalibrationStop>("/correction_service/stop");
  calibration_subscription_ = create_subscription<correction_interfaces::msg::CorrectionStatus>(
    "/correction_service/status", rclcpp::QoS(10),
    [this](correction_interfaces::msg::CorrectionStatus::SharedPtr message) {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      calibration_status_ = *message;
      calibration_status_time_ = SteadyClock::now();
    }, telemetry_subscription_options_);
  calibration_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/extnav/pose_fcu", rclcpp::QoS(10),
    [this](geometry_msgs::msg::PoseStamped::SharedPtr message) {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      calibration_external_pose_ = *message;
      calibration_pose_time_ = SteadyClock::now();
      calibration_pose_stamp_ = rclcpp::Time(message->header.stamp).nanoseconds();
    }, telemetry_subscription_options_);
  calibration_velocity_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    "/extnav/velocity_fcu", rclcpp::QoS(10),
    [this](geometry_msgs::msg::TwistStamped::SharedPtr message) {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      const auto & velocity = message->twist.linear;
      calibration_external_velocity_ = {velocity.x, velocity.y, velocity.z};
      calibration_velocity_time_ = SteadyClock::now();
      calibration_velocity_stamp_ = rclcpp::Time(message->header.stamp).nanoseconds();
    }, telemetry_subscription_options_);
}

/** Preserve physical error in raw Odin, then rotate it into the FCU's evolving local frame. */
bool OnboardControlNode::update_calibration_hold(const SteadyTime & now, const bool update_reference)
{
  // Keep the original checks and order; retain the reason only for a terminal failure snapshot.
  const auto invalid = [this](const char * reason) {
      calibration_hold_failure_ = reason;
      return false;
    };
  if (!pose_valid_ || !std::isfinite(yaw_)) {return invalid("calibration_fcu_pose_invalid");}
  if (!calibration_odometry_) {return invalid("calibration_raw_missing");}
  if (std::chrono::duration<double>(now - calibration_odometry_time_).count() > pose_timeout_seconds_) {
    return invalid("calibration_raw_stale");
  }
  const auto & odometry = *calibration_odometry_;
  if (odometry.header.frame_id != "odom" || odometry.child_frame_id != "fcu") {
    return invalid("calibration_raw_frame");
  }
  const auto & p = odometry.pose.pose.position;
  const auto & q = odometry.pose.pose.orientation;
  const auto & v = odometry.twist.twist.linear;
  const Eigen::Vector2d raw_position(p.x, p.y);
  const Eigen::Vector3d body_velocity(v.x, v.y, v.z);
  Eigen::Quaterniond raw_attitude(q.w, q.x, q.y, q.z);
  if (!raw_position.allFinite()) {return invalid("calibration_raw_xy_nonfinite");}
  if (!body_velocity.allFinite()) {return invalid("calibration_raw_velocity_nonfinite");}
  if (!raw_attitude.coeffs().allFinite() || !std::isfinite(raw_attitude.squaredNorm()) ||
    raw_attitude.squaredNorm() <= 0.0)
  {
    return invalid("calibration_raw_quaternion_invalid");
  }
  raw_attitude.normalize();
  const auto raw_rotation = raw_attitude.toRotationMatrix();
  const double raw_yaw = std::atan2(raw_rotation(1, 0), raw_rotation(0, 0));
  const double frame_yaw = normalize_angle(yaw_ - raw_yaw);
  const Eigen::Rotation2Dd raw_to_fcu(frame_yaw);
  if (!calibration_hold_initialized_) {
    // Preserve the existing hover error, not the vehicle's slightly displaced current position.
    const auto & reference = reference_state_.current();
    calibration_hold_position_ = raw_position + raw_to_fcu.inverse() *
      (reference.position - vehicle_.position).head<2>();
    calibration_hold_yaw_ = normalize_angle(raw_yaw + reference.yaw - yaw_);
    calibration_control_frame_yaw_ = frame_yaw;
    calibration_hold_initialized_ = true;
  }
  if (calibration_.state().follow_fusion) {
    // Translation/yaw estimator changes move the coordinate representation, never the anchor.
    if (update_reference) {
      const Eigen::Vector2d horizontal = vehicle_.position.head<2>() +
        raw_to_fcu * (calibration_hold_position_ - raw_position);
      reference_state_.follow_calibration(
        horizontal, normalize_angle(yaw_ + calibration_hold_yaw_ - raw_yaw));
    }
    const Eigen::Vector3d raw_velocity = raw_rotation * body_velocity;
    calibration_control_velocity_ = vehicle_.velocity;
    calibration_control_velocity_.head<2>() = raw_to_fcu * raw_velocity.head<2>();
    controller_.rotate_horizontal_frame(normalize_angle(frame_yaw - calibration_control_frame_yaw_));
    if (!calibration_using_raw_velocity_) {
      controller_.rebase_horizontal_velocity(calibration_control_velocity_.head<2>());
      calibration_using_raw_velocity_ = true;
    }
  }
  calibration_control_frame_yaw_ = frame_yaw;
  return true;
}

/** Validate the complete proposed window sequence before accepting any flight task. */
bool OnboardControlNode::validate_calibration_task(
  const ExecuteWaypoints::Request & request, std::string & reason) const
{
  const auto now = SteadyClock::now();
  bool has_calibration = false;
  for (const auto & waypoint : request.waypoints) {
    if (waypoint.calibration_tag_id < 0) {reason = "校准 Tag ID 必须为非负整数"; return false;}
    has_calibration = has_calibration || waypoint.is_calibration;
  }
  if (request.tag_search_protocol != 0 && (request.tag_search_protocol != request.TAG_SEARCH_PROTOCOL ||
    !search_config_valid_ || simulation_calibration_))
  {
    reason = "自动寻码协议或参数不匹配，模拟等待不支持寻码"; return false;
  }
  if (!has_calibration) {return true;}
  // TODO(task12-map-avoidance): revalidate transformed world targets and planner maps.
  const bool supports_calibration = request.flight_strategy == ExecuteWaypoints::Request::STRATEGY_STRAIGHT ||
    request.flight_strategy == ExecuteWaypoints::Request::STRATEGY_HOVER_ON_OBSTACLE ||
    request.flight_strategy == kLineFollow;
  if (navigation_frame_ != "odom" || request.local_coordinates || !supports_calibration)
  {
    reason = "校准点仅支持 odom 绝对坐标＋直线/遇障悬停/巡线，不支持 map、自主避障或 local_coordinates";
    return false;
  }
  if (simulation_calibration_) {return true;}
  if (!calibration_status_ || !calibration_status_->service_available ||
    std::chrono::duration<double>(now - calibration_status_time_).count() > kCalibrationStatusTimeout ||
    !calibration_owner_client_->service_is_ready() || !calibration_start_client_->service_is_ready() ||
    !calibration_clear_client_->service_is_ready())
  {
    reason = "校准服务或新版自动校准接口不可用"; return false;
  }
  const auto & status = *calibration_status_;
  if (request.tag_search_protocol && status.tag_search_protocol != request.TAG_SEARCH_PROTOCOL) {
    reason = "校准服务不支持共享下视自动寻码，请同步升级"; return false;
  }
  if (status.active || !status.automatic_owner.empty() ||
    status.application_state == status.APPLICATION_UNKNOWN)
  {
    reason = "校准服务正在操作或应用结果未知，请先完成手动操作/对账"; return false;
  }
  std::vector<int> window;
  for (std::size_t index = 0; index < request.waypoints.size(); ++index) {
    const auto & waypoint = request.waypoints[index];
    if (!waypoint.is_calibration) {continue;}
    if (!waypoint.continue_window) {window.clear();}
    const int tag = waypoint.calibration_tag_id;
    if (std::find(status.configured_tag_ids.begin(), status.configured_tag_ids.end(), tag) ==
      status.configured_tag_ids.end())
    {
      reason = "航点 " + std::to_string(index + 1) + " 使用未知 Tag " + std::to_string(tag); return false;
    }
    if (std::find(window.begin(), window.end(), tag) != window.end()) {
      reason = "航点 " + std::to_string(index + 1) + " 的 Tag 仍在沿用窗口内，请取消沿窗或更换 Tag";
      return false;
    }
    window.push_back(tag);
    if (window.size() > status.window_size) {window.erase(window.begin());}
  }
  return true;
}

/** Begin exactly once, keeping the point index and the immutable remaining goals. */
void OnboardControlNode::start_waypoint_calibration(const SteadyTime & now)
{
  // Suspend line corrections, not its reader. The camera has independent leases.
  record_line_event("calibration_hold");
  if (simulation_calibration_) {
    calibration_.simulate(now);
    set_status_message(calibration_.state().detail);
    return;
  }
  if (!calibration_status_ || !navigation_extnav_) {
    fail_active_task("自动校准缺少权威服务/extnav状态", true); return;
  }
  const auto & waypoint = *waypoint_task_.current();
  const auto & status = *calibration_status_;
  const auto & extnav = *navigation_extnav_;
  const bool next = calibration_.continues(waypoint.continue_window);
  if (next && !calibration_.matches_previous(status.service_instance_id, extnav.odin_session_id,
    status.window_revision, status.window_count != 0, status.window_state == "application_unknown"))
  {
    fail_active_task("自动校准必需窗口已失效/被修改，不能静默改为首次校准", true); return;
  }
  if (!status.service_available || status.active ||
    status.application_state == status.APPLICATION_UNKNOWN ||
    (search_.id >= 0 && status.tag_search_protocol != ExecuteWaypoints::Request::TAG_SEARCH_PROTOCOL) ||
    std::chrono::duration<double>(now - calibration_status_time_).count() > kCalibrationStatusTimeout ||
    !extnav.service_available || !extnav.odin_available || extnav.odin_session_id.empty() ||
    std::chrono::duration<double>(now - navigation_extnav_time_).count() > kCalibrationStatusTimeout ||
    !calibration_owner_client_->service_is_ready())
  {
    fail_active_task("自动校准服务/extnav不可用或存在并发操作", true); return;
  }
  if (search_.id >= 0) {
    search_.phase = tag::Phase::Observe;
    search_.center = reference_state_.current().position;
    search_.target = search_.center;
    search_.started = search_.waiting = now;
    search_.evidence.begin(get_clock()->now().nanoseconds());
    if (uses_avoidance(waypoint_task_.strategy())) {reset_avoidance();}
  }
  calibration_.begin(now, {status.service_instance_id, extnav.odin_session_id, status.window_revision},
    extnav.revision, get_clock()->now().nanoseconds(), waypoint_task_.number());
  calibration_hold_initialized_ = false;
  calibration_using_raw_velocity_ = false;
  reference_state_.hold_target();
  const auto & run = calibration_.state();
  set_status_message(run.detail);
  auto request = std::make_shared<CalibrationOwner::Request>();
  request->source_id = run.source;
  request->expected_service_instance_id = run.instance;
  request->acquire = true;
  auto handle = calibration_owner_client_->async_send_request(request);
  calibration_owner_future_ = handle.future.share();
  calibration_owner_request_ = handle.request_id;
  calibration_.claim_sent();
}

/** Reconcile application with new bridge samples and the actual MAVROS EKF output. */
void OnboardControlNode::update_waypoint_calibration(const SteadyTime & now, double dt)
{
  // A live, read-only view reflects each synchronous transition within this tick.
  const auto & run = calibration_.state();
  if (run.stage == CalibrationStage::kSimulationWait) {
    if (!calibration_.finish_simulation(now)) {return;}
    set_status_message(run.detail);
    complete_waypoint();
    return;
  }
  const auto fail = [this](const std::string & reason) {
      calibration_.failed(reason);
      fail_active_task(calibration_.state().detail, true);
    };
  if (calibration_.timed_out(now, calibration_timeout_seconds_)) {
    fail("阶段总体超时（含应用与飞控融合确认）"); return;
  }
  if (!calibration_status_ || !navigation_extnav_ ||
    std::chrono::duration<double>(now - calibration_status_time_).count() > kCalibrationStatusTimeout ||
    std::chrono::duration<double>(now - navigation_extnav_time_).count() > kCalibrationStatusTimeout)
  {
    fail("校准服务/extnav掉线"); return;
  }
  const auto & status = *calibration_status_;
  const auto & extnav = *navigation_extnav_;
  if (!status.service_available || status.service_instance_id != run.instance ||
    !extnav.service_available || !extnav.odin_available || extnav.odin_session_id != run.session)
  {
    fail("服务重启或Odin session失效"); return;
  }
  if (calibration_.owner_lost(status.automatic_owner, calibration_status_time_)) {
    fail("自动校准独占权丢失"); return;
  }
  if (ready(calibration_renew_future_)) {
    try {
      if (!calibration_renew_future_.get()->accepted) {fail("自动校准独占续租被拒绝"); return;}
    } catch (const std::exception & error) {fail(error.what()); return;}
    calibration_renew_future_ = {};
    calibration_renew_request_ = 0;
  }
  if (!calibration_renew_future_.valid() && calibration_.renewal_due(now)) {
    if (!calibration_owner_client_->service_is_ready()) {fail("独占服务掉线"); return;}
    auto request = std::make_shared<CalibrationOwner::Request>();
    request->source_id = run.source;
    request->expected_service_instance_id = run.instance;
    request->acquire = true;
    auto handle = calibration_owner_client_->async_send_request(request);
    calibration_renew_future_ = handle.future.share();
    calibration_renew_request_ = handle.request_id;
    calibration_.renewal_sent(now);
  }
  try {
    if (run.stage == CalibrationStage::kClaim && ready(calibration_owner_future_)) {
      const auto response = calibration_owner_future_.get();
      calibration_owner_future_ = {};
      calibration_owner_request_ = 0;
      if (!response->accepted) {fail(response->message); return;}
      calibration_.claimed(now, search_.id >= 0);
    }
    if (run.stage == CalibrationStage::kSearch) {
      if (status.tag_search_protocol != ExecuteWaypoints::Request::TAG_SEARCH_PROTOCOL ||
        status.application_state == status.APPLICATION_UNKNOWN ||
        status.window_revision != run.window_revision || status.active)
      {
        fail("搜索期间校准服务能力或窗口状态变化"); return;
      }
      if (!update_tag_search(now, dt)) {return;}
      calibration_.search_finished();
    }
    if (run.stage == CalibrationStage::kPrepare) {
      const bool next = calibration_.continues(waypoint_task_.current()->continue_window);
      if (next) {calibration_.reuse_window();}
      else {
        auto request = std::make_shared<CalibrationClear::Request>();
        request->stamp = get_clock()->now();
        request->source_id = run.source;
        request->sequence = calibration_.next_sequence();
        request->expected_service_instance_id = run.instance;
        request->expected_window_revision = run.window_revision;
        auto handle = calibration_clear_client_->async_send_request(request);
        calibration_clear_future_ = handle.future.share();
        calibration_clear_request_ = handle.request_id;
        calibration_.clear_sent();
      }
    }
    if (run.stage == CalibrationStage::kClear && ready(calibration_clear_future_)) {
      const auto response = calibration_clear_future_.get();
      calibration_clear_future_ = {};
      calibration_clear_request_ = 0;
      if (!calibration_.cleared(response->accepted, response->service_instance_id, response->window_revision)) {
        fail(response->message); return;
      }
    }
    if (run.stage == CalibrationStage::kStart && !calibration_start_future_.valid()) {
      // Capture the raw-frame anchor before any service can apply a correction.
      if (!update_calibration_hold(now)) {
        if (calibration_.timed_out(now, kCalibrationStatusTimeout)) {
          record_control_diagnostic(calibration_hold_failure_, true, now);
          fail("原始Odin位姿/速度不可用，无法固定校准悬停点");
        }
        return;
      }
      const bool next = calibration_.continues(waypoint_task_.current()->continue_window);
      auto request = std::make_shared<CalibrationStart::Request>();
      request->stamp = get_clock()->now();
      request->source_id = run.source;
      request->sequence = calibration_.next_sequence();
      request->operation = next ? Status::OPERATION_NEXT : Status::OPERATION_FIRST;
      request->expected_tag_id = waypoint_task_.current()->calibration_tag_id;
      request->window_size = status.window_size;
      request->expected_service_instance_id = run.instance;
      request->expected_window_revision = run.window_revision;
      request->expected_extnav_revision = run.base_revision;
      request->apply = true;
      auto handle = calibration_start_client_->async_send_request(request);
      calibration_start_future_ = handle.future.share();
      calibration_start_request_ = handle.request_id;
      calibration_.start_sent(next, request->expected_tag_id);
      set_status_message(run.detail);
    }
    if (run.stage == CalibrationStage::kStart && ready(calibration_start_future_)) {
      const auto response = calibration_start_future_.get();
      calibration_start_future_ = {};
      calibration_start_request_ = 0;
      if (!response->accepted || response->job_id.empty() ||
        response->service_instance_id != run.instance) {fail(response->message); return;}
      release_tag_watch();
      calibration_.started(response->job_id);
    }
  } catch (const std::exception & error) {fail(error.what()); return;}

  if (!calibration_.tracks(status.job_id)) {return;}
  // STOPPING also means normal capture cleanup before applying a frozen candidate.
  // Wait for the terminal result; the existing total timeout still covers stalled cleanup.
  if (status.state == Status::STATE_FAILED ||
    status.application_state == Status::APPLICATION_REJECTED ||
    status.application_state == Status::APPLICATION_UNKNOWN)
  {
    fail(status.last_error.empty() ? status.message : status.last_error); return;
  }
  calibration_.observe_application(status.state == Status::STATE_APPLYING, extnav.revision);
  if (run.follow_fusion) {
    if (calibration_velocity_time_ == SteadyTime{} ||
      std::chrono::duration<double>(now - calibration_velocity_time_).count() > pose_timeout_seconds_ ||
      !calibration_external_velocity_.allFinite())
    {
      fail("修正后 extnav 速度不可用，无法安全衔接飞控融合"); return;
    }
  }
  if (!update_calibration_hold(now)) {
    record_control_diagnostic(calibration_hold_failure_, true, now);
    fail("原始Odin位姿/速度无效或超时，无法保持校准悬停点"); return;
  }
  if (!applied_sample_matches(status, extnav, run.job, run.base_revision, run.session)) {
    return;
  }
  if (run.stage != CalibrationStage::kFusion) {
    calibration_.applied(get_clock()->now().nanoseconds());
    record_line_event("applied");
    // A first-point calibration may precede any need for a line reader.
    if (line_active_ && waypoint_task_.next() != nullptr) {line_worker_.prime();}
    set_status_message(run.detail);
  }
  const auto & pose = calibration_external_pose_.pose;
  tf2::Quaternion attitude;
  tf2::fromMsg(pose.orientation, attitude);
  double roll, pitch, yaw;
  tf2::Matrix3x3(attitude).getRPY(roll, pitch, yaw);
  const double distance = std::hypot(vehicle_.position.x() - pose.position.x,
    vehicle_.position.y() - pose.position.y);
  // A search can recover large longitudinal drift. A 30 cm arrival tolerance
  // alone can accept an EKF that is still changing coordinates under a stationary body.
  const bool searched = search_.phase == tag::Phase::Sampling && search_.direction != 0;
  const double fusion_tolerance = searched ?
    std::min(waypoint_tolerance_, search_config_.stop_error) : waypoint_tolerance_;
  const bool fused = calibration_pose_stamp_ > run.application_stamp &&
    calibration_velocity_stamp_ > run.application_stamp &&
    last_pose_time_ > run.started && last_velocity_time_ > run.started &&
    std::chrono::duration<double>(now - calibration_pose_time_).count() < pose_timeout_seconds_ &&
    pose_valid_ && velocity_valid_ && std::isfinite(distance) &&
    distance <= fusion_tolerance && std::abs(normalize_angle(yaw_ - yaw)) <= kFusionYawTolerance &&
    vehicle_.velocity.norm() <= waypoint_arrival_speed_tolerance_ &&
    calibration_external_velocity_.head<2>().norm() <= waypoint_arrival_speed_tolerance_ &&
    (vehicle_.velocity - calibration_external_velocity_).head<2>().norm() <=
    waypoint_arrival_speed_tolerance_;
  const bool check_join = line_active_ && line_reference_.history() && waypoint_task_.next() != nullptr;
  const double join_speed = searched ?
    std::min(search_config_.stop_speed, waypoint_arrival_speed_tolerance_) : waypoint_arrival_speed_tolerance_;
  const auto settled = calibration_.settle(now, fused, reference_state_.current().position.head<2>(),
    waypoint_hold_seconds_, searched || check_join, join_speed, status.window_revision);
  if (settled == CalibrationRun::Settlement::Waiting) {return;}
  if (settled == CalibrationRun::Settlement::Settling) {
    record_line_event("settling");
    return;
  }
  if (line_active_) {
    record_line_event("fused");
    line_wait_tag_ = waypoint_task_.next() != nullptr;
    line_wait_since_ = now;
  }
  stop_waypoint_calibration();
  reset_avoidance();
  navigation_reference_join_ = NavigationReferenceJoin{};
  generator_waypoint_initialized_ = false;
  set_status_message(run.detail);
  complete_waypoint();
}

/** Cancel outstanding work without waiting for camera shutdown, service replies or LAND. */
void OnboardControlNode::stop_waypoint_calibration()
{
  if (!calibration_.active()) {return;}
  const auto & run = calibration_.state();
  if (run.stage == CalibrationStage::kSimulationWait) {
    calibration_.stop();
    return;
  }
  if (calibration_using_raw_velocity_) {
    // A pose callback can precede cancellation but follow the last control tick.
    // Reframe history without overwriting a new hover reference; stale raw must not block cancel.
    update_calibration_hold(SteadyClock::now(), false);
    if (vehicle_.velocity.head<2>().allFinite()) {
      controller_.rebase_horizontal_velocity(vehicle_.velocity.head<2>());
    }
  }
  calibration_using_raw_velocity_ = false;
  calibration_hold_initialized_ = false;
  calibration_.stop();
  if (calibration_stop_client_->service_is_ready()) {
    auto request = std::make_shared<CalibrationStop::Request>();
    request->stamp = get_clock()->now();
    request->source_id = run.source;
    request->sequence = calibration_.next_sequence();
    request->job_id = run.job;
    request->expected_service_instance_id = run.instance;
    calibration_stop_client_->async_send_request(request);
  }
  if (calibration_owner_client_->service_is_ready()) {
    auto request = std::make_shared<CalibrationOwner::Request>();
    request->source_id = run.source;
    request->expected_service_instance_id = run.instance;
    request->acquire = false;
    calibration_owner_client_->async_send_request(request);
  }
  if (calibration_owner_request_) {calibration_owner_client_->remove_pending_request(calibration_owner_request_);}
  if (calibration_clear_request_) {calibration_clear_client_->remove_pending_request(calibration_clear_request_);}
  if (calibration_start_request_) {calibration_start_client_->remove_pending_request(calibration_start_request_);}
  if (calibration_renew_request_) {calibration_owner_client_->remove_pending_request(calibration_renew_request_);}
  calibration_owner_future_ = {};
  calibration_clear_future_ = {};
  calibration_start_future_ = {};
  calibration_renew_future_ = {};
  calibration_owner_request_ = calibration_clear_request_ = calibration_start_request_ = calibration_renew_request_ = 0;
}
}  // namespace onboard_control
