/** @file raw_observation.hpp
 * @brief Raw FCU pose, acquisition and callback clocks, and the matching extnav basis.
 * Shared by line following and Tag search without requiring a waypoint or camera.
 */
#pragma once

#include <cstdint>
#include <cstdlib>
#include <string>
#include <Eigen/Geometry>

namespace onboard_control
{
/** One authoritative mapping of the raw FCU frame into the executor's local task axes. */
struct RawBasis
{
  std::string session;
  std::uint64_t revision{};
  bool known{}, corrected{};
  Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
  Eigen::Vector2d translation{Eigen::Vector2d::Zero()};
  double yaw{};

  Eigen::Vector2d direction(const Eigen::Vector2d & value) const
  {
    return corrected ? Eigen::Rotation2Dd(yaw) * value : value;
  }

  Eigen::Vector2d point(const Eigen::Vector2d & value) const
  {
    return direction(value) + (corrected ? translation : Eigen::Vector2d(origin.head<2>()));
  }
};

/** One read-only observation. Consumers independently decide whether a sample is continuous. */
struct RawObservation
{
  static constexpr double kPositionSlack = .12;  // Metres allowed in addition to motion over dt.
  std::int64_t now_ns{}, raw_ns{}, raw_arrival_ns{};
  Eigen::Vector3d raw{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
  RawBasis basis;
  bool raw_valid{};
  bool repeated_jump{};  // A conflicting duplicate can invalidate a mapped line, never move its anchor.

  /** Classify the two clocks at receipt, independent of image delay or time spent in history. */
  static bool separate_clocks(std::int64_t stamp, std::int64_t arrival)
  {
    constexpr std::int64_t kEpochToleranceNs = 5'000'000'000;  // Same epoch as correction capture.
    return std::abs(stamp - arrival) > kEpochToleranceNs;
  }

  /** Preserve the raw-origin discontinuity bounds used by the line and Tag histories. */
  bool jumped_from(const Eigen::Vector3d & position, const Eigen::Quaterniond & rotation,
    double seconds) const
  {
    return (raw - position).norm() > kPositionSlack + 3. * seconds ||
      attitude.angularDistance(rotation) > .30 + 4. * seconds;
  }
};
}  // namespace onboard_control
