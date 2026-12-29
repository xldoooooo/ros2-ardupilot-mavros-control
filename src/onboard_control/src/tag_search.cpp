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
constexpr std::int64_t kDifferentEpoch = 5'000'000'000;
constexpr std::int64_t kHeaderSkew = 20'000'000;
constexpr std::int64_t kArrivalSkew = 30'000'000;
constexpr std::int64_t kPairGap = 350'000'000;  // Two distinct, recent frames, even at 7.5 Hz.
constexpr double kMinLength = .02;  // Same degenerate-axis guard as the line reference.
}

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
    if (dt < 0. || dt > .5 || (in.raw - prev.position).norm() > .12 + 3. * dt ||
      in.attitude.angularDistance(prev.attitude) > .30 + 4. * dt) {return false;}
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
  const bool uptime = std::abs(stamp - raw.back().stamp) > kDifferentEpoch;
  const auto delta = [&](const Pose & p) {return std::abs(stamp - (uptime ? p.arrival : p.stamp));};
  const auto nearest = std::min_element(raw.begin(), raw.end(),
    [&](const Pose & a, const Pose & b) {return delta(a) < delta(b);});
  if (delta(*nearest) > (uptime ? kArrivalSkew : kHeaderSkew)) {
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

void Search::bounds(const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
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

std::optional<double> Search::next_stop(const Parameters & config)
{
  if (direction == 0) {direction = evidence.seen_enroute ? -1 : 1;}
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
}  // namespace onboard_control::tag
