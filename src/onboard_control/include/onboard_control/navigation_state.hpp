/** @file navigation_state.hpp
 * @brief Own Odin identity, accepted map transforms and the navigation protection timer.
 * The caller serializes events and handles ROS, flight actions and extnav observations.
 */
#pragma once

#include <chrono>
#include <optional>
#include <string>

#include "onboard_control/navigation_frame.hpp"

namespace onboard_control
{
class NavigationState
{
public:
  using Time = std::chrono::steady_clock::time_point;
  using Now = Time (*)();
  using Origin = std::optional<Eigen::Vector3d>;

  struct Limits
  {
    // Defaults mirror the node's driver health and relocation limits.
    double status_timeout{3.0}, tf_timeout{5.0};
    double max_jump_m{2.0}, max_jump_rad{0.7853981633974483};
  };

  struct Flight
  {
    bool armed, airborne, has_task;
    bool command_seen{};  // An admitted flight command can outlive its task and output.
  };

  NavigationState() : NavigationState(Limits{}) {}
  explicit NavigationState(Limits limits, Now now = std::chrono::steady_clock::now)
  : limits_(limits), now_(now) {}

  const std::string & frame() const {return frame_;}
  const std::string & map() const {return map_;}
  const NavigationTransform & task_to_local() const {return task_to_local_;}

  void on_arm(bool airborne_start = false);
  void on_disarm();
  void observe_status(const std::string & data, Flight flight);
  void observe_transform(
    NavigationTransform candidate, const Eigen::Vector3d & position,
    const Origin & local_origin, Flight flight);
  void refresh_transform(const Origin & local_origin);

  /** Driver and TF admission precede the separate extnav check required for map tasks. */
  bool driver_ready(Time now, std::string & reason, bool allow_hold_recovery = false) const;

  bool switch_pending() const {return switch_pending_;}
  void switch_started() {switch_pending_ = true;}
  void switch_failed() {switch_pending_ = false;}

  bool needs_protection() const;
  bool identity_changed() const {return identity_changed_;}
  bool driver_silent(Time now) const
  {
    return driver_seen_ && (!driver_connected_ ||
           std::chrono::duration<double>(now - driver_time_).count() > limits_.status_timeout);
  }
  bool holding() const {return hold_started_.has_value();}
  void start_hold(Time now) {hold_started_ = now;}
  void end_hold() {hold_started_.reset();}
  std::optional<double> hold_seconds(Time now) const
  {
    if (!hold_started_) {return std::nullopt;}
    return std::chrono::duration<double>(now - *hold_started_).count();
  }

private:
  Limits limits_;
  Now now_;
  std::string frame_{"odom"}, map_, session_, fault_;
  std::optional<std::string> armed_identity_;
  std::optional<Time> hold_started_;
  bool switch_pending_{false};
  bool identity_changed_{};  // A driver restart can invalidate local odometry as well as the map.
  bool driver_seen_{false}, driver_connected_{false}, localized_{false}, tf_valid_{false};
  double driver_tf_age_{0.0};
  Time driver_time_{}, tf_time_{};
  NavigationTransform odom_from_map_, task_to_local_;
};
}  // namespace onboard_control
