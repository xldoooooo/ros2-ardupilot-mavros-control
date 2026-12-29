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
      auto & s = search_;
      if (s.token.empty() || s.token != msg.token || s.id != msg.tag_id ||
        s.phase == Phase::Sampling) {return;}
      if (!msg.error.empty()) {
        s.evidence.error = msg.error;
        s.evidence.hits = 0;
        return;
      }
      const auto & t = msg.header.stamp;
      s.evidence.observe(t.sec * 1000000000LL + t.nanosec, get_clock()->now().nanoseconds(),
        msg.visible, s.phase == Phase::Enroute);
    }, telemetry_subscription_options_);
}

/** Fence every visit, including a return to the same ID. The leg, never yaw, defines forward. */
void OnboardControlNode::prepare_tag_search(const Eigen::Vector3d & start)
{
  auto & s = search_;
  s.id = waypoint_task_.current()->calibration_tag_id;
  s.phase = Phase::Enroute;
  std::optional<Eigen::Vector3d> next;
  if (const auto * point = waypoint_task_.next()) {next = xyz(*point);}
  const auto * previous = waypoint_task_.previous();
  s.bounds(previous ? xyz(*previous) : start, xyz(*waypoint_task_.current()), next, search_config_);
  const auto stamp = get_clock()->now().nanoseconds();
  s.token = std::to_string(stamp) + "/" + std::to_string(active_command_.sequence) + "/" +
    std::to_string(waypoint_task_.index());
  s.evidence.begin(stamp);
  update_tag_watch(SteadyClock::now());
}

/** Renew a read-only lease. A broken epoch erases all approach evidence, never retargets flight. */
void OnboardControlNode::update_tag_watch(const SteadyTime & now)
{
  auto & s = search_;
  if (s.renewed == SteadyTime{} || seconds(now, s.renewed) >= .2) {
    Watch request;
    request.token = s.token;
    request.tag_id = s.id;
    tag_watch_->publish(request);
    s.renewed = now;
  }
  if (s.phase == Phase::Sampling) {return;}
  const auto in = raw_observation(now);
  const auto & samples = calibration_evidence_.samples();
  bool valid_motion = in.raw_valid;
  if (samples.raw) {
    const auto & v = samples.raw->twist.twist.linear;
    valid_motion = valid_motion && Eigen::Vector3d(v.x, v.y, v.z).allFinite();
  }
  const auto & b = in.basis;
  const auto instance = samples.status ? samples.status->service_instance_id : "";
  if ((!s.session.empty() && (s.session != b.session || s.revision != b.revision ||
    s.instance != instance)) || !valid_motion || !s.evidence.append(in))
  {
    s.evidence = {};
    s.evidence.begin(in.now_ns);
    s.evidence.error = "原始定位或会话不连续";
    s.session.clear();
    return;
  }
  s.instance = instance;
  s.session = b.session;
  s.revision = b.revision;
}

void OnboardControlNode::release_tag_watch()
{
  if (search_.token.empty()) {return;}
  search_.token.clear();
  tag_watch_->publish(Watch{});
}

void OnboardControlNode::clear_tag_search()
{
  release_tag_watch();
  search_ = {};
}

/** Start from the previous nominal stop. Never rebase the distance budget or the line frame. */
void OnboardControlNode::begin_tag_motion(const SteadyTime & now)
{
  auto & s = search_;
  const auto & c = search_config_;
  const auto stop = s.next_stop(c);
  if (!stop) {
    fail_active_task(s.axis.isZero() ? "自动寻码缺少有效入点方向，禁止移动" :
      "自动寻码可用净空或搜索范围耗尽，未找到目标", true);
    return;
  }
  if (!s.motion) {
    auto params = waypoint_reference_parameters(
      waypoint_task_.strategy(), reference_generator_parameters_, avoidance_motion_limits_);
    for (double * speed : {&params.trapezoidal.max_velocity_xy, &params.s_curve.max_velocity_xy,
        &params.second_order.max_velocity_xy}) {*speed = std::min(*speed, c.speed);}
    // On the short track, inherited trapezoidal ramps caused 10 cm of physical
    // overshoot. Cap their magnitude without increasing any profile's limits.
    for (double * a : {&params.trapezoidal.max_acceleration_xy, &params.trapezoidal.max_deceleration_xy,
        &params.s_curve.max_acceleration_xy, &params.s_curve.max_deceleration_xy,
        &params.second_order.max_acceleration_xy}) {*a = std::min(*a, c.acceleration);}
    // A normal filter can snap the last 5 cm. Finish a short search to sub-mm precision.
    auto & filter = params.second_order;
    filter.use_limited_acceleration = true;
    filter.completion_position_tolerance = std::min(filter.completion_position_tolerance, .0005);
    filter.completion_velocity_tolerance = std::min(filter.completion_velocity_tolerance, .001);
    const auto type = active_reference_generator_ == ReferenceGeneratorType::kStepPosition ?
      ReferenceGeneratorType::kTrapezoidalProfile : active_reference_generator_;
    s.motion = make_reference_generator(type, params);
  }
  // The line servo adds its retained mapping exactly once to each unadjusted sample.
  const auto origin = line_active_ ? xyz(*waypoint_task_.current()) : s.center;
  Eigen::Vector3d from = origin;
  from.head<2>() += s.axis * s.nominal;
  s.target = origin;
  s.target.head<2>() += s.axis * *stop;
  const double heading = reference_state_.current().yaw;
  s.motion->reset(from, heading, s.target, heading);
  s.stable = {};
  s.phase = Phase::Moving;
  if (uses_avoidance(waypoint_task_.strategy())) {
    reset_avoidance();  // Every new endpoint needs its own CHECK_LINE result before motion.
    s.waiting = now;
  }
  calibration_.search_progress(s.direction > 0 ? "自动寻码：沿原航段前搜" : "自动寻码：沿原航段后搜");
  set_status_message(calibration_.state().detail);
}

/** Only the arrival owner can move. One deadline includes both sides, stops and reacquisition. */
bool OnboardControlNode::update_tag_search(const SteadyTime & now, double dt)
{
  auto & s = search_;
  const auto & c = search_config_;
  auto & e = s.evidence;
  const auto fail = [this](const std::string & reason) {
      fail_active_task("自动寻码失败：" + reason, true);
      return false;
    };
  if (seconds(now, s.started) > c.timeout) {return fail("搜索超时");}
  if (s.session.empty() || s.revision != calibration_.state().base_revision ||
    s.session != calibration_.state().session || s.instance != calibration_.state().instance)
  {
    return fail("Odin raw 或定位基准失效");
  }
  const auto stamp = get_clock()->now().nanoseconds();
  const double age = (stamp - e.last_frame) * 1.e-9;
  const bool fresh = e.frames && age >= 0. && age <= c.frame_timeout;
  if (!fresh && (e.frames || seconds(now, s.waiting) >
    (s.phase == Phase::Observe ? c.camera_start : c.frame_timeout)))
  {
    return fail(e.error.empty() ? "无有效图像或下视中断" : e.error);
  }
  const bool visible = fresh && e.hits >= 2;
  s.offset = s.axis.dot((vehicle_.position - s.center).head<2>());
  if (std::abs(s.offset) > c.limit || (s.motion &&
    ((s.forward > 0. && s.offset > s.forward) || (s.backward > 0. && -s.offset > s.backward))))
  {
    return fail("实际纵向偏移越界");
  }
  const bool stopped = vehicle_.velocity.norm() <= std::min(c.stop_speed, waypoint_arrival_speed_tolerance_);
  if (s.phase == Phase::Observe || s.phase == Phase::Recheck) {
    const bool arrived = s.phase == Phase::Observe;
    if (!stopped || (vehicle_.position - reference_state_.current().position).norm() >=
      (arrived ? waypoint_tolerance_ : c.stop_error))
    {
      s.waiting = now;
      e.begin(stamp);
      return false;
    }
    if (!fresh || e.frames < 2 || !e.error.empty()) {return false;}
    if (visible) {
      // Freeze the new physical stop, never the original missing-Tag waypoint.
      s.motion.reset();
      s.phase = Phase::Sampling;
      if (uses_avoidance(waypoint_task_.strategy())) {reset_avoidance();}
      return true;
    }
    double dwell = c.observe;
#ifdef TAG_SEARCH_EXPERIMENT
    if (!arrived && c.step > 0.) {dwell = c.dwell;}
#endif
    // Let residual approach error decay before adding speed in the same direction.
    // This gate must never delay direct sampling of a visible Tag at the original hold.
    if (seconds(now, s.waiting) >= dwell && e.hits == 0 &&
      (!arrived || std::abs(s.offset) <= c.stop_error))
    {
      begin_tag_motion(now);
    }
    return false;
  }
  if (s.phase == Phase::Moving && visible && !avoidance_wait_started_) {
#ifdef TAG_SEARCH_EXPERIMENT
    if (c.step == 0.)
#endif
    {
      s.motion->request_stop();
      s.phase = Phase::Braking;
      calibration_.search_progress("自动寻码：发现目标，正在制动");
    }
  }
  if (uses_avoidance(waypoint_task_.strategy())) {
    if (!update_avoidance_reference(now, dt)) {return false;}
  } else {
    const auto sample = s.motion->update(dt);
    reference_state_.follow_search(sample);
    active_reference_phase_ = sample.phase;
  }
  const auto sample = s.motion->sample();
  const auto origin = line_active_ ? xyz(*waypoint_task_.current()) : s.center;
  s.nominal = s.axis.dot((sample.control.position - origin).head<2>());
  if (line_active_) {
    const auto step = adjust_line_reference(now, dt);
    if (!step.failure.empty()) {
      fail_active_task(step.failure, false);
      return false;
    }
  }
  const auto & reference = reference_state_.current();
  const bool settled = sample.finished && reference.velocity.norm() < .003 &&
    reference.acceleration.norm() < .01 &&
    (vehicle_.position - reference.position).norm() < std::min(c.stop_error, waypoint_tolerance_);
  if (!settled || !stopped) {s.stable = {}; return false;}
  if (s.stable == SteadyTime{}) {s.stable = now;}
  if (seconds(now, s.stable) < waypoint_hold_seconds_) {return false;}
  reference_state_.stop_translation();
  s.phase = Phase::Recheck;
  if (uses_avoidance(waypoint_task_.strategy())) {reset_avoidance();}
  s.waiting = now;
  e.begin(stamp);
  calibration_.search_progress("自动寻码：停车后用新帧复核");
  return false;
}

/** Progress is tied to the original business index. Only the arrival transaction sets calibration_active. */
void OnboardControlNode::fill_tag_search(guided_interfaces::msg::ControlStatus & msg) const
{
  const auto & s = search_;
  const auto & samples = calibration_evidence_.samples();
  const auto & run = calibration_.state();
  msg.tag_search_protocol = search_config_valid_ && !simulation_calibration_ && samples.status &&
    samples.status->service_available && samples.status->tag_search_protocol == msg.TAG_SEARCH_PROTOCOL &&
    seconds(SteadyClock::now(), samples.status_time) <= CalibrationEvidence::kStatusTimeout ? msg.TAG_SEARCH_PROTOCOL : 0;
  msg.tag_search_id = s.id;
  msg.tag_search_seen = s.evidence.seen_enroute;
  msg.tag_search_offset_m = s.offset;
  msg.tag_search_limit_m = s.direction == 0 ? search_config_.limit :
    (s.direction > 0 ? s.forward : s.backward);
  msg.tag_search_detail = run.detail;
  switch (s.phase) {
    case Phase::Idle:
      msg.tag_search_phase = search_failure_.empty() ? "idle" : "failed";
      msg.tag_search_detail = search_failure_;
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
    case Phase::Moving: msg.tag_search_phase = s.direction > 0 ? "forward" : "backward"; break;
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
