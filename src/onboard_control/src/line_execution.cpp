/** @file line_execution.cpp
 * @brief Join optional images to the original waypoint executor. The control tick only exchanges snapshots.
 */
#include "onboard_control/onboard_control_node.hpp"

#include <cmath>
#include <sstream>
#include <nlohmann/json.hpp>

namespace onboard_control
{
/** Snapshot the exact extnav sample convention. Missing status is never an identity transform. */
RawObservation OnboardControlNode::raw_observation(const SteadyTime & now) const
{
  RawObservation input;
  input.now_ns = get_clock()->now().nanoseconds();
  if (navigation_extnav_) {
    const auto & e = *navigation_extnav_;
    auto & b = input.basis;
    b.session = e.odin_session_id;
    b.revision = e.revision;
    b.corrected = e.correction_valid;
    b.origin = {e.lever_arm_x_m, e.lever_arm_y_m, e.lever_arm_z_m};
    b.translation = {e.correction_x_m, e.correction_y_m};
    b.yaw = e.correction_yaw_deg * std::acos(-1.) / 180.;
    const auto mode = b.corrected ? "tag_world_xy_local_z" : "local_identity_origin";
    b.known = e.interface_version == "2.0" && e.service_available && e.odin_available &&
      !b.session.empty() && e.final_sample_available && e.final_sample_odin_session_id == b.session &&
      e.final_sample_revision == b.revision && e.final_sample_correction_valid == b.corrected &&
      e.final_sample_reference_mode == mode && e.horizontal_reference_mode == mode &&
      std::chrono::duration<double>(now - navigation_extnav_time_).count() <= 3.;
  }
  if (calibration_odometry_) {
    const auto & odom = *calibration_odometry_;
    const auto & p = odom.pose.pose.position;
    const auto & q = odom.pose.pose.orientation;
    input.raw_ns = static_cast<std::int64_t>(odom.header.stamp.sec) * 1000000000LL + odom.header.stamp.nanosec;
    input.raw_arrival_ns = calibration_odometry_arrival_ns_;
    input.raw = {p.x, p.y, p.z};
    input.attitude = {q.w, q.x, q.y, q.z};
    // The refresh Odin header uses device uptime. Preserve it to detect resets, but match
    // such samples by callback arrival, exactly as the independent correction synchronizer does.
    constexpr double epoch_tolerance_s = 5.;
    const double delta = std::abs((input.now_ns - input.raw_ns) * 1.e-9);
    input.raw_valid = odom.header.frame_id == "odom" && odom.child_frame_id == "fcu" &&
      std::chrono::duration<double>(now - calibration_odometry_time_).count() <= pose_timeout_seconds_ &&
      input.raw_ns > 0 && input.raw_arrival_ns > 0 &&
      (delta <= pose_timeout_seconds_ || delta > epoch_tolerance_s);
  }
  return input;
}

/** Only the line worker and reference need the immutable endpoints of the active segment. */
line::Input OnboardControlNode::line_input(const SteadyTime & now) const
{
  line::Input input{raw_observation(now)};
  input.task = line_task_;
  input.segment = waypoint_task_.number();
  input.ground_z = line_ground_z_;
  const auto xy = [](const auto & point) -> line::Vec2 {
      const auto & p = point.position;
      return {p.x, p.y};
    };
  // The previous immutable waypoint defines the line, not the shifted physical hover after fusion.
  const auto * previous = waypoint_task_.previous();
  input.start = previous ? xy(*previous) : line_start_;
  input.goal = xy(*waypoint_task_.current());
  return input;
}

/** This runs after the ordinary generator, before yaw and mapped-goal arrival checks. */
OnboardControlNode::LineStep OnboardControlNode::adjust_line_reference(const SteadyTime & now, double dt)
{
  auto input = line_input(now);
  const bool waiting = line_wait_tag_;
  if (line_wait_tag_ && calibration_status_ && calibration_status_time_ > line_wait_since_) {
    const auto & tag = *calibration_status_;
    if (tag.service_instance_id == calibration_instance_ && tag.job_id == calibration_job_ &&
      tag.resources_released && !tag.active && !tag.automatic_owner_releasing && tag.automatic_owner.empty())
    {
      line_wait_tag_ = false;
      line_last_frame_ = now;
    }
  }
  // Withhold local residuals until the previous transaction releases its write lock.
  // The shared reader remains alive, even while only the confirmed raw fit can be used.
  input.waiting_camera = line_wait_tag_;
  input.searching = search_.motion != nullptr;
  line_reference_.prepare(input);
  std::optional<line::Observation> sample;
  // An initial calibration already inside the arrival radius cannot apply any
  // lateral correction. Defer the reader until an actual line segment or search.
  const bool initial_hold = !waypoint_task_.previous() && waypoint_task_.current()->is_calibration &&
    (input.goal - input.start).norm() <= waypoint_tolerance_;
  if (!line_wait_tag_ && (input.searching || !initial_hold)) {
    sample = line_worker_.exchange(input, line_reference_.history());
  }
  if (sample) {line_last_frame_ = now;}
  const bool usable = line_adjustment_.usable;
  const bool neutral = line_adjustment_.neutral;
  auto adjusted = reference_state_.current();
  line_adjustment_ = line_reference_.apply(input, sample, vehicle_.position.head<2>(),
    !input.searching && active_reference_generator_ == ReferenceGeneratorType::kStepPosition,
    waypoint_tolerance_, dt, adjusted);
  reference_state_.apply_line_correction(adjusted);
  // Record the new segment and basis, not the previous pre-fusion adjustment.
  if (waiting && !line_wait_tag_) {record_line_event("resume");}
  if (sample || usable != line_adjustment_.usable || (!usable && neutral != line_adjustment_.neutral) ||
    now - line_last_event_ >= std::chrono::milliseconds(200))
  {
    line_last_event_ = now;
    const auto & a = line_adjustment_;
    const auto event = a.usable ? (a.accepted ? "observed" : "extension") :
      (a.neutral ? "straight" : "returning");
    record_line_event(event, sample ? sample->stamp_ns : 0);
  }
  if (line_adjustment_.guard) {
    record_line_event("guard");
    return {false, "巡线保护，停止任务并悬停：" + line_adjustment_.reason};
  }
  return {line_adjustment_.settled, {}};
}

/** Do not let a command cancellation, mode change or last waypoint retain a camera or geometry. */
void OnboardControlNode::stop_line()
{
  if (!line_active_) {return;}
  line_worker_.release();
  record_line_event("stop");
  line_active_ = line_wait_tag_ = false;
  line_adjustment_ = {};
  line_reference_ = {};
}

/** A human-readable status independent of planner and required Tag status. */
std::string OnboardControlNode::line_detail(const SteadyTime & now) const
{
  if (!line_active_) {return "";}
  if (calibration_stage_ != CalibrationStage::kIdle && !search_.motion) {
    return "校准悬停期间暂停巡线修正";
  }
  std::ostringstream text;
  const auto & a = line_adjustment_;
  if (a.usable) {
    text << (a.age_s < .16 ? "巡线观测" : "延长线") << " · 修正 " << std::lround(a.position * 1000.)
         << " mm · 观测 " << std::lround(a.age_s * 1000.) << " ms";
  } else if (!a.neutral) {
    text << "巡线平滑回退 · 剩余修正 " << std::lround(a.position * 1000.) << " mm";
  } else {
    text << "巡线按直线执行";
  }
  if (line_wait_tag_) {text << " · 等待校准事务释放";}
  else {
    if (line_worker_.detail() != "相机已就绪") {text << " · " << line_worker_.detail();}
    if (now - line_last_frame_ > std::chrono::seconds(1) &&
      (line_worker_.detail() == "相机已就绪" || line_worker_.detail() == "等待相机"))
    {
      text << " · 图像中断或处理停滞";
    }
    if (!a.reason.empty() && (!a.usable || a.age_s > .16)) {text << " · " << a.reason;}
  }
  return text.str();
}

/** Bounded snapshots only. The existing diagnostic thread formats and writes them after unlocking. */
void OnboardControlNode::record_line_event(const char * event, std::int64_t frame_ns)
{
  if (!line_active_ || !diagnostic_log_) {return;}
  if (line_events_.size() >= 64) {++line_events_dropped_; return;}
  line_events_.push_back({event, get_clock()->now().nanoseconds(), frame_ns,
    line_task_, waypoint_task_.number(), navigation_extnav_ ? navigation_extnav_->revision : 0,
    line_worker_.skipped(), line_events_dropped_, line_adjustment_, line_reference_.history(),
    line_worker_.detail(), navigation_extnav_ ? navigation_extnav_->odin_session_id : ""});
}

/** The records also distinguish an unavailable worker from a valid empty scene. */
void OnboardControlNode::flush_line_events(const std::vector<LineEvent> & events)
{
  for (const auto & e : events) {
    const auto & a = e.adjustment;
    nlohmann::json row{{"event", e.event}, {"time_ns", e.time_ns}, {"frame_ns", e.frame_ns},
      {"task", e.task}, {"segment", e.segment}, {"session", e.session}, {"revision", e.revision},
      {"reason", a.reason}, {"camera", e.camera}, {"station_m", a.station}, {"residual_m", a.residual},
      {"error_m", a.cross_track}, {"heading_rad", a.heading}, {"age_s", a.age_s},
      {"distance_m", a.distance}, {"travel_m", a.travel}, {"shift_m", a.position}, {"velocity", a.velocity},
      {"mapped", a.mapped}, {"mapped_goal", {a.goal.x(), a.goal.y()}}, {"settled", a.settled},
      {"task_shift_m", a.task_offset.y()}, {"along_shift_m", a.longitudinal},
      {"uncertainty_m", a.uncertainty}, {"acceleration", a.acceleration},
      {"ipc_skipped", e.skipped}, {"log_dropped", e.dropped}};
    if (e.history) {
      const auto & h = *e.history;
      row["raw_point"] = {h.point.x(), h.point.y()};
      row["raw_direction"] = {h.direction.x(), h.direction.y()};
      row["last_raw_xy"] = {h.observed_at.x(), h.observed_at.y()};
      row["stamp_ns"] = h.stamp_ns;
      row["span_m"] = h.span;
      row["qualities"] = {h.position_quality, h.direction_quality};
      if (h.anchor) {
        row["raw_anchor"] = {h.anchor->point.x(), h.anchor->point.y()};
        row["raw_anchor_direction"] = {h.anchor->direction.x(), h.anchor->direction.y()};
      }
    }
    std::fprintf(diagnostic_log_.get(), "[LINE_FOLLOW] %s\n",
      row.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace).c_str());
  }
}
}  // namespace onboard_control
