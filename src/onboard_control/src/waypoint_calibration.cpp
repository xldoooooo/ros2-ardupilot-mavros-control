/** @file waypoint_calibration.cpp
 * @brief Nonblocking Tag arrival actions using the existing calibration and LAND paths.
 */
#include "onboard_control/onboard_control_node.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control
{
namespace
{
using Status = correction_interfaces::msg::CorrectionStatus;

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
  // Keep the latest accepted sample and at most one outstanding frame fault.
  calibration_odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
    declare_parameter<std::string>("calibration_odometry_topic", "/odin1/odometry_highfreq"),
    rclcpp::SensorDataQoS().keep_last(1),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
      const auto entered = SteadyClock::now();
      const auto arrival_ns = get_clock()->now().nanoseconds();
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      const auto acquired = SteadyClock::now();
      // Diagnostics include rejected packets; only the accepted source refreshes the hold.
      record_receive(raw_diagnostic_, info, message->header.stamp, entered, acquired);
      calibration_evidence_.observe(std::move(message), arrival_ns, entered, calibration_hold_.anchored());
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
      calibration_evidence_.observe(*message);
      check_fusion_identity();
    }, telemetry_subscription_options_);
  calibration_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/extnav/pose_fcu", rclcpp::QoS(10),
    [this](geometry_msgs::msg::PoseStamped::SharedPtr message) {
      const auto entered = SteadyClock::now();
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      if (!calibration_evidence_.observe(*message, entered)) {calibration_.interrupt_fusion();}
    }, telemetry_subscription_options_);
  calibration_velocity_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    "/extnav/velocity_fcu", rclcpp::QoS(10),
    [this](geometry_msgs::msg::TwistStamped::SharedPtr message) {
      const auto entered = SteadyClock::now();
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      if (!calibration_evidence_.observe(*message, entered)) {calibration_.interrupt_fusion();}
    }, telemetry_subscription_options_);
}

/** Preserve physical error in raw Odin, then rotate it into the FCU's evolving local frame. */
const char * OnboardControlNode::update_calibration_hold(const SteadyTime & now, const bool update_reference)
{
  const auto & samples = calibration_evidence_.samples();
  // Only a terminal failure is logged by the caller.
  const double yaw = measurements_.attitude().yaw;
  if (!measurements_.pose().valid || !std::isfinite(yaw)) {return "calibration_fcu_pose_invalid";}
  if (samples.rejected_frame) {return "calibration_raw_frame";}
  if (!samples.raw) {return "calibration_raw_missing";}
  if (std::chrono::duration<double>(now - samples.raw_time).count() > pose_timeout_seconds_) {
    return "calibration_raw_stale";
  }
  const auto & odometry = *samples.raw;
  const auto & p = odometry.pose.pose.position;
  const auto & q = odometry.pose.pose.orientation;
  const auto & v = odometry.twist.twist.linear;
  const CalibrationHold::Raw raw{{p.x, p.y}, {v.x, v.y, v.z}, Eigen::Quaterniond(q.w, q.x, q.y, q.z)};
  const auto step = calibration_hold_.project(raw, measurements_.motion(), yaw, reference_state_.current(),
    calibration_.state().follow_fusion, update_reference);
  if (step.failure) {return step.failure;}
  if (step.target) {
    reference_state_.follow_calibration(step.target->position, step.target->yaw);
  }
  if (step.transfer) {
    controller_.rotate_horizontal_frame(step.transfer->rotation);
    if (step.transfer->rebase) {
      controller_.rebase_horizontal_velocity(calibration_hold_.state().control_velocity.head<2>());
    }
  }
  return nullptr;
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
  if (navigation_.frame() != "odom" || request.local_coordinates || !supports_calibration)
  {
    reason = "校准点仅支持 odom 绝对坐标＋直线/遇障悬停/巡线，不支持 map、自主避障或 local_coordinates";
    return false;
  }
  if (simulation_calibration_) {return true;}
  if (!calibration_evidence_.available(now) ||
    !calibration_owner_client_->service_is_ready() || !calibration_start_client_->service_is_ready() ||
    !calibration_clear_client_->service_is_ready())
  {
    reason = "校准服务或新版自动校准接口不可用"; return false;
  }
  const auto & status = *calibration_evidence_.samples().status;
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
  const auto & samples = calibration_evidence_.samples();
  if (!samples.status || !samples.extnav) {
    fail_active_task("自动校准缺少权威服务/extnav状态", true); return;
  }
  const auto & waypoint = *waypoint_task_.current();
  const auto & status = *samples.status;
  const auto & extnav = *samples.extnav;
  const bool next = calibration_.continues(waypoint.continue_window);
  if (next && !calibration_.matches_previous(status.service_instance_id, extnav.odin_session_id,
    status.window_revision, status.window_count != 0, status.window_state == "application_unknown"))
  {
    fail_active_task("自动校准必需窗口已失效/被修改，不能静默改为首次校准", true); return;
  }
  if (!calibration_evidence_.can_claim(now, search_.active(), ExecuteWaypoints::Request::TAG_SEARCH_PROTOCOL) ||
    !calibration_owner_client_->service_is_ready())
  {
    fail_active_task("自动校准服务/extnav不可用或存在并发操作", true); return;
  }
  if (search_.active()) {
    search_.arrive(now, get_clock()->now().nanoseconds(), reference_state_.current().position);
    if (uses_avoidance(waypoint_task_.strategy())) {reset_avoidance();}
  }
  calibration_.begin(now, {status.service_instance_id, extnav.odin_session_id, status.window_revision},
    extnav.revision, get_clock()->now().nanoseconds(), waypoint_task_.number());
  calibration_hold_.reset();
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

/** Even a mismatch between consecutive control ticks breaks continuous confirmation. */
void OnboardControlNode::check_fusion_identity()
{
  const auto & run = calibration_.state();
  if (run.stage == CalibrationStage::kFusion &&
    (!calibration_evidence_.same_session(run) || !calibration_evidence_.applied(run)))
  {
    calibration_.interrupt_fusion();
  }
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
  if (!calibration_evidence_.current(now)) {
    fail("校准服务/extnav掉线"); return;
  }
  if (!calibration_evidence_.same_session(run)) {
    fail("服务重启或Odin session失效"); return;
  }
  const auto & samples = calibration_evidence_.samples();
  const auto & status = *samples.status;
  const auto & extnav = *samples.extnav;
  if (calibration_.owner_lost(status.automatic_owner, samples.status_time)) {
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
      calibration_.claimed(now, search_.active());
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
      if (const char * failure = update_calibration_hold(now)) {
        if (calibration_.timed_out(now, CalibrationEvidence::kStatusTimeout)) {
          record_control_diagnostic(failure, true, now);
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

  if (run.stage != CalibrationStage::kRun && run.stage != CalibrationStage::kFusion) {return;}
  const bool same_job = calibration_.tracks(status.job_id);
  // STOPPING can be normal capture cleanup. Only a failure of our own job is terminal.
  if (same_job && (status.state == Status::STATE_FAILED ||
    status.application_state == Status::APPLICATION_REJECTED ||
    status.application_state == Status::APPLICATION_UNKNOWN))
  {
    fail(status.last_error.empty() ? status.message : status.last_error); return;
  }
  // An unrelated heartbeat must not freeze the raw hover anchor or mask a loss of odometry.
  calibration_.observe_application(same_job && status.state == Status::STATE_APPLYING, extnav.revision);
  if (run.follow_fusion && !calibration_evidence_.velocity_ready(now, pose_timeout_seconds_)) {
    fail("修正后 extnav 速度不可用，无法安全衔接飞控融合"); return;
  }
  if (const char * failure = update_calibration_hold(now)) {
    record_control_diagnostic(failure, true, now);
    fail("原始Odin位姿/速度无效或超时，无法保持校准悬停点"); return;
  }
  if (!calibration_evidence_.applied(run)) {return;}
  const bool first_application = run.stage != CalibrationStage::kFusion;
  if (first_application || run.application_time == SteadyTime{}) {
    calibration_.applied(SteadyClock::now(), get_clock()->now().nanoseconds(),
      extnav.revision, status.window_revision);
  }
  if (first_application) {
    record_line_event("applied");
    // A first-point calibration may precede any need for a line reader.
    if (line_run_.active() && waypoint_task_.next() != nullptr) {line_worker_.prime();}
    set_status_message(run.detail);
  }
  // A search can recover large longitudinal drift. A 30 cm arrival tolerance
  // alone can accept an EKF that is still changing coordinates under a stationary body.
  const bool searched = search_.searched();
  const double fusion_tolerance = searched ?
    std::min(waypoint_tolerance_, search_config_.stop_error) : waypoint_tolerance_;
  const auto & pose = measurements_.pose();
  const auto & velocity = measurements_.velocity();
  const auto through = calibration_evidence_.fusion_through(now, get_clock()->now().nanoseconds(), run,
    {measurements_.motion(), measurements_.attitude().yaw, pose, velocity},
    pose_timeout_seconds_, fusion_tolerance, waypoint_arrival_speed_tolerance_);
  const bool check_join = line_run_.active() && line_reference_.history() && waypoint_task_.next() != nullptr;
  const double join_speed = searched ?
    std::min(search_config_.stop_speed, waypoint_arrival_speed_tolerance_) : waypoint_arrival_speed_tolerance_;
  const auto settled = calibration_.settle(now, through, reference_state_.current().position.head<2>(),
    waypoint_hold_seconds_, searched || check_join, join_speed);
  if (settled == CalibrationRun::Settlement::Waiting) {return;}
  if (settled == CalibrationRun::Settlement::Settling) {
    record_line_event("settling");
    return;
  }
  if (line_run_.active()) {
    record_line_event("fused");
    line_run_.fused(now, waypoint_task_.next() != nullptr);
  }
  stop_waypoint_calibration();
  reset_avoidance();
  segment_.calibration_finished();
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
  if (calibration_hold_.state().using_raw_velocity) {
    // A pose callback can precede cancellation but follow the last control tick.
    // Reframe history without overwriting a new hover reference; stale raw must not block cancel.
    update_calibration_hold(SteadyClock::now(), false);
    if (measurements_.motion().velocity.head<2>().allFinite()) {
      controller_.rebase_horizontal_velocity(measurements_.motion().velocity.head<2>());
    }
  }
  calibration_hold_.reset();
  calibration_.stop();
  // An empty Stop targets any active job. Release alone retires our source and
  // cancels its own work even if the claim or start reply never arrived.
  if (!run.job.empty() && calibration_stop_client_->service_is_ready()) {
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
