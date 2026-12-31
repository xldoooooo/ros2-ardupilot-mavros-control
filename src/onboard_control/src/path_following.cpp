/** @file path_following.cpp
 * @brief 按空间投影控速，保留横向位置闭环和终点定点保持。
 */
#include "onboard_control/navigation_frame.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace onboard_control
{
namespace
{
// 在到点半径内留出低速、短距离的定点收尾，避免渐近减速永远进不了保持。
constexpr double kCaptureDistance = .03;  // m
constexpr double kCaptureSpeed = .05;  // m/s
constexpr double kProgressRatio = .10;  // 每个超时窗口至少应看到同向参考位移的十分之一。

class PathFollowing final : public WaypointGuidance
{
public:
  explicit PathFollowing(const ReferenceGeneratorParameters & parameters)
  : limits_(parameters.s_curve), yaw_limit_(parameters.max_yaw_rate) {}

  /** 每段重新建立几何，起步不继承上段的速度或停滞记录。 */
  void reset(const Eigen::Vector3d & start, double yaw,
    const Eigen::Vector3d & target, double heading) override
  {
    start_ = start;
    goal_ = {};
    goal_.control.position = target;
    goal_.control.yaw = heading;
    goal_.finished = true;
    sample_ = {};
    sample_.control.position = start;
    sample_.control.yaw = yaw;
    sample_.phase = ReferencePhase::kAccelerating;
    speed_ = acceleration_ = stalled_seconds_ = 0.;
    paused_ = reversing_ = false;
    progress_origin_ = start;
  }

  GeneratedReference sample() const override {return sample_;}

  /** 修正目标几何后再投影。地图平移的导数不能成为前向追赶指令。 */
  GeneratedReference advance(const GuidanceInput & input, NavigationReferenceJoin & join) override
  {
    const auto goal = join.update(goal_, input.dt);
    const auto yaw = limit_yaw_reference(sample_.control.yaw, goal.control.yaw, input.dt, yaw_limit_);
    sample_ = {};
    auto & out = sample_.control;
    out.yaw = yaw.yaw;
    sample_.yaw_rate = yaw.yaw_rate;
    const Eigen::Vector3d leg = goal.control.position - start_;
    const double length = leg.norm();
    if (length > kCaptureDistance) {
      const Eigen::Vector3d tangent = leg / length;
      const Eigen::Vector3d offset = input.measured.position - start_;
      // 平缓航段按水平投影定进度，陡坡按高度定进度，避免短轴上的噪声放大。
      const double station = leg.head<2>().norm() >= std::abs(leg.z()) ?
        tangent.head<2>().dot(offset.head<2>()) / tangent.head<2>().squaredNorm() :
        offset.z() / tangent.z();
      const double remaining = length - station;
      const bool horizontal = leg.head<2>().norm() > kCaptureDistance;
      if (std::abs(remaining) > kCaptureDistance || std::abs(speed_) > kCaptureSpeed ||
        (horizontal && (input.position_conflict || (paused_ && input.raw_stationary))))
      {
        // 高度始终留在航段内。近竖直移动只需要守住 XY，不能把厘米级偏差当成航向。
        out.position = start_ + tangent * std::clamp(station, 0., length);
        if (horizontal) {
          const Eigen::Vector2d axis = leg.head<2>().normalized();
          out.position.head<2>() = start_.head<2>() + axis * axis.dot(offset.head<2>());
          out.along_track = {axis, limits_.max_acceleration_xy};
        }
        follow(input, tangent, remaining);
        return sample_;
      }
    }

    speed_ = acceleration_ = stalled_seconds_ = 0.;
    paused_ = reversing_ = false;
    progress_origin_ = input.measured.position;
    out.position = goal.control.position;
    sample_.finished = goal.finished && yaw.finished;
    sample_.phase = sample_.finished ? ReferencePhase::kComplete : ReferencePhase::kCruising;
    return sample_;
  }

private:
  /** 只看最近一次实质推进，既不累计任务进度，也不将反向抖动算作前进。 */
  bool stalled(const GuidanceInput & input, const Eigen::Vector3d & tangent, double remaining)
  {
    const auto & position = input.measured.position;
    // 原始数据恢复后 EKF 仍可能持续反向外推，在两者重新一致前保持制动。
    const bool conflict = input.position_conflict || (input.raw_stationary && (paused_ || speed_ != 0.));
    const bool stopped = stalled_seconds_ >= input.progress_timeout;
    if (conflict || (!stopped && speed_ * remaining <= 0.)) {
      progress_origin_ = position;
      stalled_seconds_ = 0.;
      return conflict;
    }
    if (!stopped) {
      // 低速收尾仍检查冻结。制动时保留触发前的分辨率，避免噪声反复解锁。
      progress_resolution_ = kProgressRatio * std::abs(speed_) * input.progress_timeout;
    }
    const double movement = tangent.dot(input.measured.position - progress_origin_);
    const double progress = remaining < 0. ? -movement : movement;
    if (progress >= progress_resolution_) {
      progress_origin_ = position;
      stalled_seconds_ = 0.;
    } else if (!stopped) {
      stalled_seconds_ += input.dt;
    } else if (progress <= -progress_resolution_) {
      progress_origin_ = position;
    }
    return stalled_seconds_ >= input.progress_timeout;
  }

  /** 以剩余距离决定目标速度。仅对速度变化限加速度与 jerk，不积分虚拟位置。 */
  void follow(const GuidanceInput & input, const Eigen::Vector3d & tangent, double remaining)
  {
    const double cruise = path_limit(tangent, limits_.max_velocity_xy, limits_.max_velocity_z);
    const double drive = path_limit(tangent, limits_.max_acceleration_xy, limits_.max_acceleration_z);
    const double brake = path_limit(tangent, limits_.max_deceleration_xy, limits_.max_deceleration_z);
    const double jerk = path_limit(tangent, limits_.max_jerk_xy, limits_.max_jerk_z);
    // 在 v²/(2b) 之外预留 v*b/j 距离，用于建立制动加速度。
    const double margin = brake * brake / jerk;
    auto & along = sample_.control.along_track;
    paused_ = along.active() && stalled(input, tangent, remaining);
    const double magnitude = std::min(cruise,
      std::sqrt(margin * margin + 2. * brake * std::abs(remaining)) - margin);
    // 越过终点后反向控速返回，不能将大幅定位跳变直接交给定点位置环。
    const double target = paused_ ? 0. : std::copysign(magnitude, remaining);
    const double delta = target - speed_;
    const double step = jerk * std::max(0., input.dt);
    // 越接近目标速度，允许的加速度越小，留够以同一 jerk 回零的空间。
    const double desired = std::copysign(std::sqrt(step * step + 2. * jerk * std::abs(delta)) - step, delta);
    const double next = std::clamp(acceleration_ + std::clamp(desired - acceleration_, -step, step),
      reversing_ ? -drive : -brake, reversing_ ? brake : drive);
    const double previous = speed_;
    speed_ = std::clamp(speed_ + next * input.dt, -cruise, cruise);
    if (paused_) {
      speed_ = std::clamp(speed_, std::min(previous, 0.), std::max(previous, 0.));
    } else {
      reversing_ = speed_ < 0.;
    }
    acceleration_ = input.dt > 0. ? (speed_ - previous) / input.dt : 0.;
    sample_.control.velocity = tangent * speed_;
    sample_.control.acceleration = tangent * acceleration_;
    if (reversing_) {along.tangent *= -1.;}
    if (paused_) {
      // 速度测量也可能失真，只允许有限的减速过程，参考归零后不再施加沿程推力。
      along.braking = along.tangent.dot(sample_.control.acceleration.head<2>());
    }
    sample_.phase = paused_ || speed_ * delta < 0. ? ReferencePhase::kDecelerating :
      (std::abs(speed_) < cruise - 1.e-6 ? ReferencePhase::kAccelerating : ReferencePhase::kCruising);
  }

  JerkLimitedSCurveParameters limits_;
  double yaw_limit_;
  Eigen::Vector3d start_, progress_origin_;
  GeneratedReference goal_, sample_;
  double speed_{}, acceleration_{}, stalled_seconds_{}, progress_resolution_{};
  bool paused_{}, reversing_{};
};
}  // namespace

std::unique_ptr<WaypointGuidance> make_waypoint_guidance(
  ReferenceGeneratorType type, const ReferenceGeneratorParameters & parameters)
{
  if (type == ReferenceGeneratorType::kPathFollow) {
    if (!valid_reference_generator_parameters(parameters)) {
      throw std::invalid_argument("路径跟随限额必须为有限正数");
    }
    return std::make_unique<PathFollowing>(parameters);
  }
  return make_reference_generator(type, parameters);
}
}  // namespace onboard_control
