/** @file local_measurements.hpp
 * @brief Keep FCU-local pose and velocity samples independent of the control reference.
 * Arrival times use the same steady clock as the caller's guards, after decoding each sample.
 */
#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

#include "onboard_control/dob_controller.hpp"

namespace onboard_control
{
template<typename Clock = std::chrono::steady_clock>
class LocalMeasurements
{
public:
  using Time = typename Clock::time_point;
  struct Attitude
  {
    double roll{}, pitch{}, yaw{};
  };
  struct Evidence
  {
    bool valid{};
    Time received{};
    Time entered{};
    // A stream without source stamps can only prove callback order. Do not drop a known clock.
    std::optional<std::int64_t> source_ns;
    bool progressing{true};  // Repeated transport must not certify continuous fusion.

    /** Preserve the existing timeout clock after decoding, separately from callback entry. */
    void record(Time entry, std::int64_t stamp)
    {
      received = Clock::now();
      entered = entry;
      progressing = !source_ns || stamp > *source_ns;
      // Compare adjacent samples. A single future stamp must not block all later transactions.
      if (stamp != 0) {source_ns = stamp;}
    }
  };
  struct HomeAltitude
  {
    double metres{};
    Time received{};
  };

  const VehicleKinematics & motion() const {return motion_;}
  const Attitude & attitude() const {return attitude_;}
  const Evidence & pose() const {return pose_;}
  const Evidence & velocity() const {return velocity_;}
  const HomeAltitude & home_altitude() const {return home_altitude_;}

  /** Decode on the caller's thread after committing position, before validity and receipt time. */
  template<typename Decode>
  void observe_pose(const Eigen::Vector3d & position, Decode decode,
    Time entered = Clock::now(), std::int64_t stamp = 0)
  {
    motion_.position = position;
    attitude_ = decode();
    pose_.valid = motion_.position.allFinite() && std::isfinite(attitude_.roll) &&
      std::isfinite(attitude_.pitch) && std::isfinite(attitude_.yaw);
    pose_.record(entered, stamp);
  }

  /** Store the velocity observation with its own callback and source times. */
  void observe_velocity(const Eigen::Vector3d & velocity,
    Time entered = Clock::now(), std::int64_t stamp = 0)
  {
    motion_.velocity = velocity;
    velocity_.valid = motion_.velocity.allFinite();
    velocity_.record(entered, stamp);
  }

  /** Non-finite Home updates leave the last usable height and its time untouched. */
  void observe_home_altitude(double metres)
  {
    if (std::isfinite(metres)) {
      home_altitude_.metres = metres;
      home_altitude_.received = Clock::now();
    }
  }

  // Reboot invalidates the evidence but leaves the last values available for diagnosis.
  void invalidate_after_boot()
  {
    pose_.valid = false;
    velocity_.valid = false;
    pose_.source_ns.reset();
    velocity_.source_ns.reset();
  }

  /** Keep the original inclusive reporting and strict control timeout comparisons. */
  bool fresh(Time now, double timeout) const
  {
    return complete() && elapsed(now, pose_) <= timeout && elapsed(now, velocity_) <= timeout;
  }
  bool missing_or_stale(Time now, double timeout) const
  {
    return !complete() || elapsed(now, pose_) > timeout || elapsed(now, velocity_) > timeout;
  }

private:
  bool complete() const
  {
    return pose_.valid && velocity_.valid &&
           pose_.received != Time{} && velocity_.received != Time{};
  }

  static double elapsed(Time now, const Evidence & sample)
  {
    return std::chrono::duration<double>(now - sample.received).count();
  }

  VehicleKinematics motion_;
  Attitude attitude_;
  Evidence pose_, velocity_;
  HomeAltitude home_altitude_;
};
}  // namespace onboard_control
