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
  return calibration_evidence_.raw_observation(now, get_clock()->now().nanoseconds(), pose_timeout_seconds_);
}

/** Only the line worker and reference need the immutable endpoints of the active segment. */
line::Input OnboardControlNode::line_input(const SteadyTime & now) const
{
  line::Input input{raw_observation(now)};
  input.task = line_run_.task();
  input.segment = waypoint_task_.number();
  input.ground_z = line_ground_z_;
  const auto live = projected_waypoint_goal();
  input.start = live.line_start;
  input.goal = live.position.head<2>();
  if (waypoint_task_.has_map_source()) {
    const auto & accepted = segment_.accepted_goal();
    input.follow(accepted.line_start, accepted.position.head<2>());
  }
  return input;
}

/** This runs after the ordinary generator, before yaw and mapped-goal arrival checks. */
OnboardControlNode::LineStep OnboardControlNode::adjust_line_reference(const SteadyTime & now, double dt)
{
  // A guard ends this route irrevocably. Never re-accept a camera frame during braking.
  if (line_adjustment_.guard) {
    if (reference_state_.current().along_track.braking) {return {false, {}};}
    return {false, "巡线保护，停止任务并悬停：" + line_adjustment_.reason};
  }
  auto input = line_input(now);
  const auto waiting = line_run_.awaiting_release();
  const bool resumed = waiting && calibration_evidence_.released(calibration_.state(), *waiting);
  if (resumed) {line_run_.camera_released(now);}
  // Withhold local residuals until the previous transaction releases its write lock.
  // The shared reader remains alive, even while only the confirmed raw fit can be used.
  input.waiting_camera = line_run_.awaiting_release().has_value();
  input.searching = search_.has_motion();
  line_reference_.prepare(input);
  std::optional<line::Observation> sample;
  // An initial calibration already inside the arrival radius cannot apply any
  // lateral correction. Defer the reader until an actual line segment or search.
  const bool initial_hold = !waypoint_task_.previous() && waypoint_task_.current()->is_calibration &&
    (input.goal - input.start).norm() <= waypoint_tolerance_;
  if (!input.waiting_camera && (input.searching || !initial_hold)) {
    sample = line_worker_.exchange(input, line_reference_.history());
  }
  if (sample) {line_run_.received_frame(now);}
  const bool usable = line_adjustment_.usable;
  const bool neutral = line_adjustment_.neutral;
  auto adjusted = reference_state_.current();
  line_adjustment_ = line_reference_.apply(input, sample, measurements_.motion().position.head<2>(),
    !input.searching && segment_.step(),
    waypoint_tolerance_, dt, adjusted);
  reference_state_.apply_line_correction(adjusted);
  // Record the new segment and basis, not the previous pre-fusion adjustment.
  if (resumed) {record_line_event("resume");}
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
    if (adjusted.along_track.braking) {
      // An immediate position hold would restore full PD on an extrapolating FCU estimate.
      const auto message = "巡线保护，停止推进，等待定位恢复后悬停：" + line_adjustment_.reason;
      set_status_message(message, StatusLogLevel::kWarn);
      publish_result(flight_.command(), guided_interfaces::msg::CommandResult::STATUS_RUNNING,
        false, message, waypoint_task_.number(), waypoint_task_.count());
      return {false, {}};
    }
    return {false, "巡线保护，停止任务并悬停：" + line_adjustment_.reason};
  }
  return {line_adjustment_.settled, {}};
}

/** Do not let a command cancellation, mode change or last waypoint retain a camera or geometry. */
void OnboardControlNode::stop_line()
{
  if (!line_run_.active()) {return;}
  line_worker_.release();
  record_line_event("stop");
  line_run_.finish();
  line_adjustment_ = {};
  line_reference_ = {};
}

/** A human-readable status independent of planner and required Tag status. */
std::string OnboardControlNode::line_detail(const SteadyTime & now) const
{
  if (!line_run_.active()) {return "";}
  if (line_adjustment_.guard) {return "巡线保护，制动中：" + line_adjustment_.reason;}
  if (calibration_.active() && !search_.has_motion()) {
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
  if (line_run_.awaiting_release()) {text << " · 等待校准事务释放";}
  else {
    if (line_worker_.detail() != "相机已就绪") {text << " · " << line_worker_.detail();}
    if (line_run_.stalled(now) &&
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
  if (!line_run_.active() || !diagnostic_log_) {return;}
  if (line_events_.size() >= 64) {++line_events_dropped_; return;}
  const auto & extnav = calibration_evidence_.samples().extnav;
  line_events_.push_back({event, get_clock()->now().nanoseconds(), frame_ns,
    line_run_.task(), waypoint_task_.number(), extnav ? extnav->revision : 0,
    line_worker_.skipped(), line_events_dropped_, line_adjustment_, line_reference_.history(),
    line_worker_.detail(), extnav ? extnav->odin_session_id : ""});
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
