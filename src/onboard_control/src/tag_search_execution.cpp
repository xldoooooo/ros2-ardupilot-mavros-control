/** @file tag_search_execution.cpp
 * @brief Read-only approach observations and low-speed local references before FIRST/NEXT.
 */
#include "onboard_control/onboard_control_node.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control
{
namespace
{
using Phase = tag::Phase;
using Observation = correction_interfaces::msg::TagObservation;
using Watch = correction_interfaces::msg::TagWatch;

// Bound both the commanded excursion and the actual offset including the stopping margin.
constexpr double kMaxSearchTargetM = 1.0;
constexpr double kMaxSearchLimitM = 1.12;

double seconds(tag::Time now, tag::Time then)
{
  return std::chrono::duration<double>(now - then).count();
}

Eigen::Vector3d xyz(const guided_interfaces::msg::Waypoint & point)
{
  const auto & p = point.position;
  return {p.x, p.y, p.z};
}
}  // namespace

/** Set up small, latest-only messages once. Never subscribe the control loop to images. */
void OnboardControlNode::initialize_tag_search()
{
  auto & c = search_config_;
  c.speed = declare_parameter("tag_search_speed_mps", .15);
  c.acceleration = declare_parameter("tag_search_acceleration_mps2", .12);
  c.limit = declare_parameter("tag_search_limit_m", .60);
  c.clearance = declare_parameter("tag_search_forward_clearance_m", 0.);
  c.margin = declare_parameter("tag_search_margin_m", .12);
  c.observe = declare_parameter("tag_search_observe_seconds", 1.2);
  c.timeout = declare_parameter("tag_search_timeout_seconds", 32.);
  c.frame_timeout = declare_parameter("tag_search_frame_timeout_seconds", .5);
  c.camera_start = declare_parameter("tag_search_camera_start_seconds", 4.);
  c.stop_speed = declare_parameter("tag_search_stop_speed_mps", .04);
  c.stop_error = declare_parameter("tag_search_stop_error_m", .025);
  search_config_valid_ = c.acceleration > 0. && std::isfinite(c.acceleration) &&
    c.speed > 0. && c.speed <= .15 && c.limit > 0. && c.limit <= kMaxSearchLimitM &&
    c.clearance >= 0. && c.clearance <= kMaxSearchLimitM &&
    c.margin > 0. && c.margin < c.limit && c.limit <= kMaxSearchTargetM + c.margin &&
    c.stop_speed > 0. && c.stop_speed < c.speed && c.stop_error > 0. && c.stop_error <= c.margin &&
    c.observe > 0. && c.timeout > c.observe && std::isfinite(c.timeout) &&
    c.camera_start > 0. && c.camera_start < c.timeout &&
    c.frame_timeout > 0. && c.frame_timeout <= c.camera_start;
#ifdef TAG_SEARCH_EXPERIMENT
  c.step = declare_parameter("tag_search_step_m", 0.);
  c.dwell = declare_parameter("tag_search_dwell_seconds", .5);
  search_config_valid_ = search_config_valid_ && c.step >= 0. && c.step <= c.limit && c.dwell > 0.;
#endif
  if (!search_config_valid_) {
    RCLCPP_WARN(get_logger(), "自动寻码参数无效，停用寻码，保留原航点校准");
  }
  auto qos = rclcpp::SensorDataQoS().keep_last(1);
  tag_watch_ = create_publisher<Watch>("/correction_service/tag_watch", qos);
  tag_observations_ = create_subscription<Observation>("/correction_service/tag_observation", qos,
    [this](const Observation & msg) {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      if (!search_.admit_frame(msg.token, msg.tag_id, msg.error)) {return;}
      const auto & t = msg.header.stamp;
      search_.observe(t.sec * 1000000000LL + t.nanosec, get_clock()->now().nanoseconds(), msg.visible);
    }, telemetry_subscription_options_);
}

/** Fence every visit, including a return to the same ID. The leg, never yaw, defines forward. */
void OnboardControlNode::prepare_tag_search(const Eigen::Vector3d & start)
{
  std::optional<Eigen::Vector3d> next;
  if (const auto * point = waypoint_task_.next()) {next = xyz(*point);}
  const auto * previous = waypoint_task_.previous();
  const auto & current = *waypoint_task_.current();
  search_.prepare(current.calibration_tag_id, previous ? xyz(*previous) : start, xyz(current), next, search_config_);
  search_.start_watch(get_clock()->now().nanoseconds(), flight_.command().sequence, waypoint_task_.index());
  update_tag_watch(SteadyClock::now());
}

/** Publish renewals before inspecting this tick's raw sample. */
void OnboardControlNode::update_tag_watch(const SteadyTime & now)
{
  const auto & s = search_.visit();
  if (search_.renewal_due(now)) {
    Watch request;
    request.token = s.token;
    request.tag_id = s.id;
    tag_watch_->publish(request);
    search_.watch_sent(now);
  }
  if (s.phase == Phase::Sampling) {return;}
  const auto in = raw_observation(now);
  const auto & samples = calibration_evidence_.samples();
  bool valid_motion = in.raw_valid;
  if (samples.raw) {
    const auto & v = samples.raw->twist.twist.linear;
    valid_motion = valid_motion && Eigen::Vector3d(v.x, v.y, v.z).allFinite();
  }
  search_.append(in, samples.status ? samples.status->service_instance_id : "", valid_motion);
}

void OnboardControlNode::release_tag_watch()
{
  if (search_.release_watch()) {tag_watch_->publish(Watch{});}
}

void OnboardControlNode::clear_tag_search()
{
  release_tag_watch();
  search_.end_visit();
}

/** Start from the previous nominal stop. Never rebase the distance budget or the line frame. */
void OnboardControlNode::begin_tag_motion(const SteadyTime & now)
{
  const auto & s = search_.visit();
  const auto stop = search_.next_stop(search_config_);
  if (!stop) {
    fail_active_task(s.sweep.axis.isZero() ? "自动寻码缺少有效入点方向，禁止移动" :
      "自动寻码可用净空或搜索范围耗尽，未找到目标", true);
    return;
  }
  if (!search_.has_motion()) {
    search_.create_motion(segment_.method(), waypoint_reference_parameters(
      waypoint_task_.strategy(), reference_generator_parameters_, avoidance_motion_limits_), search_config_);
  }
  const auto origin = line_run_.active() ? xyz(*waypoint_task_.current()) : s.center;
  search_.move(origin, *stop, reference_state_.current().yaw);
  if (uses_avoidance(waypoint_task_.strategy())) {
    reset_avoidance();  // Every new endpoint needs its own CHECK_LINE result before motion.
    search_.wait_for_clearance(now);
  }
  calibration_.search_progress(s.sweep.direction > 0 ? "自动寻码：沿原航段前搜" : "自动寻码：沿原航段后搜");
  set_status_message(calibration_.state().detail);
}

/** Execute one search decision and apply line adjustments before measuring the stop dwell. */
bool OnboardControlNode::update_tag_search(const SteadyTime & now, double dt)
{
  using Action = tag::Search::Action;
  const auto & c = search_config_;
  const auto & run = calibration_.state();
  const auto fail = [this](const std::string & reason) {
      fail_active_task("自动寻码失败：" + reason, true);
      return false;
    };
  if (const auto * reason = search_.invalid(now, c, run.base_revision, run.session, run.instance)) {
    return fail(reason);
  }
  const auto stamp = get_clock()->now().nanoseconds();
  const auto & measured = measurements_.motion();
  const auto decision = search_.decide(now, stamp, c, {measured, reference_state_.current(),
    waypoint_tolerance_, waypoint_arrival_speed_tolerance_, avoidance_wait_started_.has_value()});
  switch (decision.action) {
    case Action::Fail: return fail(decision.error);
    case Action::Wait: return false;
    case Action::Move: begin_tag_motion(now); return false;
    case Action::Sample:
      if (uses_avoidance(waypoint_task_.strategy())) {reset_avoidance();}
      return true;
    case Action::Brake: calibration_.search_progress("自动寻码：发现目标，正在制动"); break;
    case Action::Follow: break;
  }
  if (uses_avoidance(waypoint_task_.strategy())) {
    if (!update_avoidance_reference(now, dt)) {return false;}
  } else {
    const auto sample = search_.advance(dt);
    reference_state_.follow_search(sample);
    segment_.sampled(sample);
  }
  const auto origin = line_run_.active() ? xyz(*waypoint_task_.current()) : search_.visit().center;
  const auto sample = search_.measure(origin);
  if (line_run_.active()) {
    const auto step = adjust_line_reference(now, dt);
    if (!step.failure.empty()) {
      fail_active_task(step.failure, false);
      return false;
    }
  }
  if (!search_.settled(now, sample.finished, decision.stopped, reference_state_.current(),
    measured.position, std::min(c.stop_error, waypoint_tolerance_), waypoint_hold_seconds_)) {return false;}
  reference_state_.stop_translation();
  search_.recheck(now, stamp);
  if (uses_avoidance(waypoint_task_.strategy())) {reset_avoidance();}
  calibration_.search_progress("自动寻码：停车后用新帧复核");
  return false;
}

/** Progress is tied to the original business index. Only the arrival transaction sets calibration_active. */
void OnboardControlNode::fill_tag_search(guided_interfaces::msg::ControlStatus & msg) const
{
  const auto & s = search_.visit();
  const auto & samples = calibration_evidence_.samples();
  const auto & run = calibration_.state();
  msg.tag_search_protocol = search_config_valid_ && !simulation_calibration_ && samples.status &&
    samples.status->service_available && samples.status->tag_search_protocol == msg.TAG_SEARCH_PROTOCOL &&
    seconds(SteadyClock::now(), samples.status_time) <= CalibrationEvidence::kStatusTimeout ? msg.TAG_SEARCH_PROTOCOL : 0;
  msg.tag_search_id = s.id;
  msg.tag_search_seen = s.evidence.seen_enroute;
  msg.tag_search_offset_m = s.offset;
  msg.tag_search_limit_m = s.sweep.direction == 0 ? search_config_.limit :
    (s.sweep.direction > 0 ? s.sweep.forward : s.sweep.backward);
  msg.tag_search_detail = run.detail;
  switch (s.phase) {
    case Phase::Idle:
      msg.tag_search_phase = search_.failure().empty() ? "idle" : "failed";
      msg.tag_search_detail = search_.failure();
      break;
    case Phase::Enroute:
      msg.tag_search_phase = "enroute";
      msg.tag_search_detail = s.evidence.seen_enroute ? "途中已见目标" : "途中观察";
      if (!s.evidence.error.empty()) {msg.tag_search_detail = s.evidence.error;}
      break;
    case Phase::Observe:
      msg.tag_search_phase = "observe";
      msg.tag_search_detail = "入点悬停观察";
      break;
    case Phase::Moving: msg.tag_search_phase = s.sweep.direction > 0 ? "forward" : "backward"; break;
    case Phase::Braking: msg.tag_search_phase = "braking"; break;
    case Phase::Recheck: msg.tag_search_phase = "recheck"; break;
    case Phase::Sampling:
      msg.tag_search_phase = run.stage == CalibrationStage::kFusion ? "fusion" : "sampling";
      if (run.stage == CalibrationStage::kRun && samples.status &&
        samples.status->job_id == run.job)
      {
        const auto & job = *samples.status;
        // APPLICATION_PENDING is already set when a request with apply=true is accepted.
        if (job.state == job.STATE_APPLYING) {
          msg.tag_search_detail = "采样已收敛，正在应用修正";
        } else if (job.state == job.STATE_CONVERGED ||
          (job.converged && (job.state == job.STATE_STOPPING || job.state == job.STATE_SUCCEEDED)))
        {
          msg.tag_search_detail = "采样已收敛，等待应用对账";
        }
      }
      break;
  }
}
}  // namespace onboard_control
