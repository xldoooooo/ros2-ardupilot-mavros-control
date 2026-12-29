/** @file tag_search.cpp
 * @brief Time-match visibility to Odin and bound search targets without changing mission waypoints.
 */
#include "onboard_control/tag_search.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control::tag
{
namespace
{
// Match the camera and correction synchronizer defaults, including the Odin uptime clock fallback.
constexpr std::int64_t kMaxAge = 200'000'000;
constexpr std::int64_t kHeaderSkew = 20'000'000;
constexpr std::int64_t kArrivalSkew = 30'000'000;
constexpr std::int64_t kPairGap = 350'000'000;  // Two distinct, recent frames, even at 7.5 Hz.
constexpr double kMinLength = .02;  // Same degenerate-axis guard as the line reference.

double seconds(Time now, Time then)
{
  return std::chrono::duration<double>(now - then).count();
}
}  // namespace

/** Check the same raw discontinuities as line history, even for straight flight. */
bool Evidence::append(const RawObservation & in)
{
  if (!in.raw_valid || !in.basis.known || !in.raw.allFinite() ||
    !in.attitude.coeffs().allFinite() || std::abs(in.attitude.norm() - 1.) > .001)
  {
    return false;
  }
  if (!raw.empty()) {
    const auto & prev = raw.back();
    const double dt = (in.raw_ns - prev.stamp) * 1.e-9;
    if (dt == 0.) {return in.now_ns - prev.arrival <= 500'000'000;}
    if (dt < 0. || dt > .5 || in.jumped_from(prev.position, prev.attitude, dt)) {return false;}
    if (in.raw_arrival_ns < prev.arrival) {
      // The host can visit the same image time twice even as Odin uptime advances.
      *this = {};
      begin(in.now_ns);
    }
  }
  raw.push_back({in.raw_ns, in.raw_arrival_ns, in.raw, in.attitude});
  while (raw.size() > 128 || in.now_ns - raw.front().arrival > kMaxAge + kArrivalSkew) {
    raw.pop_front();
    if (raw.empty()) {return false;}
  }
  return true;
}

/** A stale or unmatchable frame is never a negative sighting. */
void Evidence::observe(std::int64_t stamp, std::int64_t now, bool visible, bool enroute)
{
  if (stamp <= since || stamp <= last_frame || stamp > now || now - stamp > kMaxAge || raw.empty()) {
    return;
  }
  const bool uptime = RawObservation::separate_clocks(raw.back().stamp, raw.back().arrival);
  const auto delta = [&](const Pose & p) {return std::abs(stamp - (uptime ? p.arrival : p.stamp));};
  const auto nearest = std::min_element(raw.begin(), raw.end(),
    [&](const Pose & a, const Pose & b) {return delta(a) < delta(b);});
  // A pose delivered before exposure by more than the skew is not a match. A late packet
  // with an accurate acquisition stamp can still match an equally delayed image.
  if (delta(*nearest) > (uptime ? kArrivalSkew : kHeaderSkew) ||
    uptime != RawObservation::separate_clocks(nearest->stamp, nearest->arrival) ||
    stamp - nearest->arrival > kArrivalSkew)
  {
    error = "图像与 Odin raw 不同步";
    return;
  }
  error.clear();
  hits = visible ? (stamp - last_frame <= kPairGap ? hits + 1 : 1) : 0;
  last_frame = stamp;
  ++frames;
  if (enroute && visible) {
    last_seen_pose = *nearest;
    last_seen = stamp;
    if (hits >= 2) {seen_enroute = true;}
  }
}

void Sweep::bounds(const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
  const std::optional<Eigen::Vector3d> & next, const Parameters & config)
{
  const Eigen::Vector2d delta = (goal - start).head<2>();
  if (delta.norm() <= kMinLength) {return;}
  axis = delta.normalized();
  // A climb does not establish a clear horizontal return at the new altitude.
  if (std::abs(goal.z() - start.z()) < .001) {backward = std::min(config.limit, delta.norm());}
  forward = std::min(config.limit, config.clearance);
  if (next && std::abs(goal.z() - next->z()) < .001) {
    const Eigen::Vector2d onward = (*next - goal).head<2>();
    if (onward.norm() > kMinLength && onward.normalized().dot(axis) >= .99939) {
      forward = std::max(forward, std::min(config.limit, onward.norm()));
    }
  }
}

std::optional<double> Sweep::next_stop(const Parameters & config, double nominal, bool seen_enroute)
{
  if (direction == 0) {direction = seen_enroute ? -1 : 1;}
  for (;;) {
    const double extent = (direction > 0 ? forward : backward) - config.margin;
    if (extent > 0. && extent - direction * nominal > .001) {
#ifdef TAG_SEARCH_EXPERIMENT
      if (config.step > 0.) {
        return direction * std::min(extent, direction * nominal + config.step);
      }
#endif
      return direction * extent;
    }
    if (reversed) {return {};}
    reversed = true;
    direction = -direction;
  }
}

void Search::failed(const std::string & reason)
{
  if (active()) {failure_ = "Tag " + std::to_string(visit_.id) + "：" + reason;}
}

void Search::end_visit()
{
  visit_ = {};
  motion_.reset();
}

void Search::prepare(int id, const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
  const std::optional<Eigen::Vector3d> & next, const Parameters & config)
{
  visit_.id = id;
  visit_.phase = Phase::Enroute;
  visit_.sweep.bounds(start, goal, next, config);
}

void Search::start_watch(std::int64_t stamp, std::uint64_t sequence, std::size_t index)
{
  visit_.token = std::to_string(stamp) + "/" + std::to_string(sequence) + "/" + std::to_string(index);
  visit_.evidence.begin(stamp);
}

bool Search::renewal_due(Time now) const
{
  return visit_.renewed == Time{} || seconds(now, visit_.renewed) >= .2;
}

bool Search::release_watch()
{
  if (visit_.token.empty()) {return false;}
  visit_.token.clear();
  return true;
}

/** A broken epoch erases all approach evidence without retargeting the active segment. */
void Search::append(const RawObservation & input, const std::string & instance, bool valid_motion)
{
  auto & s = visit_;
  const auto & b = input.basis;
  if ((!s.session.empty() && (s.session != b.session || s.revision != b.revision ||
    s.instance != instance)) || !valid_motion || !s.evidence.append(input))
  {
    s.evidence = {};
    s.evidence.begin(input.now_ns);
    s.evidence.error = "原始定位或会话不连续";
    s.session.clear();
    return;
  }
  s.instance = instance;
  s.session = b.session;
  s.revision = b.revision;
}

/** Reject stale tokens and camera errors before reading the image clock. */
bool Search::admit_frame(const std::string & token, int id, const std::string & error)
{
  auto & s = visit_;
  if (s.token.empty() || s.token != token || s.id != id || s.phase == Phase::Sampling) {return false;}
  if (!error.empty()) {
    s.evidence.error = error;
    s.evidence.hits = 0;
    return false;
  }
  return true;
}

void Search::observe(std::int64_t stamp, std::int64_t now, bool visible)
{
  visit_.evidence.observe(stamp, now, visible, visit_.phase == Phase::Enroute);
}

void Search::arrive(Time now, std::int64_t stamp, const Eigen::Vector3d & center)
{
  visit_.phase = Phase::Observe;
  visit_.center = visit_.target = center;
  visit_.started = visit_.waiting = now;
  visit_.evidence.begin(stamp);
}

const char * Search::invalid(Time now, const Parameters & c, std::uint64_t revision,
  const std::string & session, const std::string & instance) const
{
  if (seconds(now, visit_.started) > c.timeout) {return "搜索超时";}
  if (visit_.session.empty() || visit_.revision != revision ||
    visit_.session != session || visit_.instance != instance)
  {
    return "Odin raw 或定位基准失效";
  }
  return nullptr;
}

/** Only a stopped arrival or recheck may authorize sampling. A moving hit first requests braking. */
Search::Decision Search::decide(Time now, std::int64_t stamp, const Parameters & c, const Flight & flight)
{
  auto & s = visit_;
  auto & e = s.evidence;
  const auto & sweep = s.sweep;
  const double age = (stamp - e.last_frame) * 1.e-9;
  const bool fresh = e.frames && age >= 0. && age <= c.frame_timeout;
  if (!fresh && (e.frames || seconds(now, s.waiting) >
    (s.phase == Phase::Observe ? c.camera_start : c.frame_timeout)))
  {
    return {Action::Fail, false, e.error.empty() ? "无有效图像或下视中断" : e.error};
  }
  const bool visible = fresh && e.hits >= 2;
  const auto & vehicle = flight.vehicle;
  s.offset = sweep.axis.dot((vehicle.position - s.center).head<2>());
  if (std::abs(s.offset) > c.limit || (motion_ &&
    ((sweep.forward > 0. && s.offset > sweep.forward) ||
    (sweep.backward > 0. && -s.offset > sweep.backward))))
  {
    return {Action::Fail, false, "实际纵向偏移越界"};
  }
  const bool stopped = vehicle.velocity.norm() <= std::min(c.stop_speed, flight.speed_limit);
  if (s.phase == Phase::Observe || s.phase == Phase::Recheck) {
    const bool arrived = s.phase == Phase::Observe;
    if (!stopped || (vehicle.position - flight.reference.position).norm() >=
      (arrived ? flight.tolerance : c.stop_error))
    {
      s.waiting = now;
      e.begin(stamp);
      return {Action::Wait};
    }
    if (!fresh || e.frames < 2 || !e.error.empty()) {return {Action::Wait};}
    if (visible) {
      // Freeze the new physical stop, never the original missing-Tag waypoint.
      motion_.reset();
      s.phase = Phase::Sampling;
      return {Action::Sample};
    }
    double dwell = c.observe;
#ifdef TAG_SEARCH_EXPERIMENT
    if (!arrived && c.step > 0.) {dwell = c.dwell;}
#endif
    // Residual approach error may delay motion but must never delay direct sampling.
    if (seconds(now, s.waiting) >= dwell && e.hits == 0 &&
      (!arrived || std::abs(s.offset) <= c.stop_error))
    {
      return {Action::Move};
    }
    return {Action::Wait};
  }
  if (s.phase == Phase::Moving && visible && !flight.waiting_for_clearance) {
#ifdef TAG_SEARCH_EXPERIMENT
    if (c.step == 0.)
#endif
    {
      motion_->request_stop();
      s.phase = Phase::Braking;
      return {Action::Brake, stopped};
    }
  }
  return {Action::Follow, stopped};
}

std::optional<double> Search::next_stop(const Parameters & config)
{
  return visit_.sweep.next_stop(config, visit_.nominal, visit_.evidence.seen_enroute);
}

/** Apply search-only speed limits without modifying the normal waypoint profile. */
void Search::create_motion(ReferenceGeneratorType type, ReferenceGeneratorParameters params,
  const Parameters & c)
{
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
  motion_ = make_reference_generator(motion_method(type), params);
}

/** The line servo adds its retained mapping exactly once to each unadjusted sample. */
void Search::move(const Eigen::Vector3d & origin, double stop, double heading)
{
  Eigen::Vector3d from = origin;
  from.head<2>() += visit_.sweep.axis * visit_.nominal;
  visit_.target = origin;
  visit_.target.head<2>() += visit_.sweep.axis * stop;
  motion_->reset(from, heading, visit_.target, heading);
  visit_.stable = {};
  visit_.phase = Phase::Moving;
}

void Search::resume(const ControlReference & reference)
{
  // A sighting made before the obstacle wait cannot authorize a restart.
  visit_.stable = {};
  visit_.phase = Phase::Moving;
  motion_->reset(reference.position, reference.yaw, visit_.target, reference.yaw);
}

GeneratedReference Search::measure(const Eigen::Vector3d & origin)
{
  const auto sample = motion_->sample();
  visit_.nominal = visit_.sweep.axis.dot((sample.control.position - origin).head<2>());
  return sample;
}

/** Inspect the reference after any line adjustment. A moving vehicle restarts the entire dwell. */
bool Search::settled(Time now, bool finished, bool stopped, const ControlReference & reference,
  const Eigen::Vector3d & position, double tolerance, double hold_seconds)
{
  const bool settled = finished && reference.velocity.norm() < .003 &&
    reference.acceleration.norm() < .01 && (position - reference.position).norm() < tolerance;
  if (!settled || !stopped) {visit_.stable = {}; return false;}
  if (visit_.stable == Time{}) {visit_.stable = now;}
  if (seconds(now, visit_.stable) < hold_seconds) {return false;}
  return true;
}

void Search::recheck(Time now, std::int64_t stamp)
{
  visit_.phase = Phase::Recheck;
  visit_.waiting = now;
  visit_.evidence.begin(stamp);
}
}  // namespace onboard_control::tag
