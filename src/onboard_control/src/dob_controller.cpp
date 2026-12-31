/**
 * @file dob_controller.cpp
 * @brief PD+DOB, mode-selected acceleration slew and attitude/thrust mapping.
 */
#include "onboard_control/dob_controller.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control
{
namespace
{

constexpr double kEpsilon = 1.0e-8;  // Small vector norm guard for normalization.
// Copter 4.6.3 原生位置控制的油门低通为 2 Hz，等待五个时间常数再采样。
constexpr double kThrottleTau = 1.0 / (2.0 * M_PI * 2.0);
constexpr double kWindowSeconds = 0.2;  // 接管前估计窗口。
constexpr double kFadeSeconds = 0.2;  // 首拍推力差额的退出时间。

/** 以线性插值的回读驱动一阶低通，兼容非等间隔数据。 */
double filter_thrust(double previous, double from, double to, double dt)
{
  const double weight = dt / (2.0 * kThrottleTau + dt);
  return previous + weight * (from + to - 2.0 * previous);
}

/** 按向量模长限幅，避免改变未饱和方向。 */
Eigen::Vector2d clamp_norm(const Eigen::Vector2d & value, const double maximum)
{
  const double norm = value.norm();
  if (norm <= maximum || norm < kEpsilon) {
    return value;
  }
  return value * (maximum / norm);
}

}  // namespace

/** ATTITUDE_TARGET 回读在飞控油门滤波前，直接使用会在快速变推力时产生阶跃。 */
void TakeoffWindow::add_thrust(double time, double thrust)
{
  if (!std::isfinite(time) || !std::isfinite(thrust) || thrust <= 0.0 || thrust >= 1.0) {
    *this = TakeoffWindow{};
    return;
  }
  const double dt = time - last_time_;
  if (filter_start_ < 0.0 || dt <= 0.0 || dt > kMaxGap) {
    samples_.clear();
    filter_start_ = time;
    filtered_ = thrust;
  } else {
    filtered_ = filter_thrust(filtered_, last_thrust_, thrust, dt);
  }
  last_time_ = time;
  last_thrust_ = thrust;
}

/** 在每个垂速时间点，用最近的输入将滤波输出推算到同一时刻。 */
void TakeoffWindow::add_velocity(double time, double velocity)
{
  if (!std::isfinite(time) || !std::isfinite(velocity) || filter_start_ < 0.0 ||
    time - filter_start_ < 5.0 * kThrottleTau || time < last_time_ || time - last_time_ > kMaxGap)
  {
    samples_.clear();
    return;
  }
  if (!samples_.empty() &&
    (time <= samples_.back().time || time - samples_.back().time > kMaxGap))
  {
    samples_.clear();
  }
  const double thrust = filter_thrust(filtered_, last_thrust_, last_thrust_, time - last_time_);
  samples_.push_back({time, velocity, thrust});
  while (samples_.size() > 1 && time - samples_[1].time >= kWindowSeconds) {
    samples_.pop_front();
  }
}

/** 由速度增量减去同期分段推力逆映射的时间积分，得到平均扰动。 */
std::optional<TakeoffWindow::Estimate> TakeoffWindow::estimate(
  double now, const ControllerParameters & p) const
{
  if (samples_.empty() || !std::isfinite(now) || now < last_time_ ||
    now - last_time_ > kMaxGap || now < samples_.back().time ||
    now - samples_.back().time > kMaxGap)
  {
    return std::nullopt;
  }
  const Sample & start = samples_.front();
  const Sample & end = samples_.back();
  const double duration = end.time - start.time;
  if (duration < kWindowSeconds) {
    return std::nullopt;
  }
  const auto input = [&p](double thrust) {
      const double slope = thrust <= p.hover_throttle ?
        1.0 / p.hover_throttle : (p.thrust_ratio - 1.0) / (1.0 - p.hover_throttle);
      return p.gravity * (thrust - p.hover_throttle) * slope;
    };
  double integral = 0.0;
  double first_integral = 0.0;
  const Sample * middle = &start;
  for (std::size_t i = 1; i < samples_.size(); ++i) {
    const auto & a = samples_[i - 1];
    const auto & b = samples_[i];
    integral += 0.5 * (input(a.thrust) + input(b.thrust)) * (b.time - a.time);
    if (b.time - start.time <= duration * 0.5) {
      middle = &b;
      first_integral = integral;
    }
  }
  // 每段间隔上限小于半窗，两个子窗都有数据。
  const double first = (middle->velocity - start.velocity - first_integral) /
    (middle->time - start.time);
  const double second = (end.velocity - middle->velocity - (integral - first_integral)) /
    (end.time - middle->time);
  const double disturbance = (end.velocity - start.velocity - integral) / duration;
  const double latest = input(filter_thrust(filtered_, last_thrust_, last_thrust_, now - last_time_));
  const double half_spread = 0.5 * std::abs(first - second);
  if (!std::isfinite(disturbance) || !std::isfinite(half_spread) || !std::isfinite(latest) ||
    std::abs(disturbance) > p.max_disturbance || std::abs(latest) > p.max_acceleration_z ||
    latest + p.gravity < p.min_total_acceleration_z)
  {
    return std::nullopt;
  }
  return Estimate{latest, disturbance, half_spread};
}

/** Initialize observer and output history before the first control cycle. */
DobController::DobController(const ControllerParameters & parameters)
: parameters_(parameters)
{
  reset();
}

/** Clear observer and issued acceleration when attitude control stops. */
void DobController::reset()
{
  handover_.reset();
  observer_state_.setZero();
  disturbance_.setZero();
  previous_input_.setZero();
}

/** 首拍使用本次起飞的估计值，水平轴保持常规初始化。 */
bool DobController::start_takeoff_handover(const TakeoffWindow & window, double now)
{
  const auto estimate = window.estimate(now, parameters_);
  if (!estimate) {
    return false;
  }
  handover_ = Handover{*estimate};
  return true;
}

/** Re-express all horizontal history together; leave vertical control untouched. */
void DobController::rotate_horizontal_frame(const double yaw_delta) noexcept
{
  const Eigen::Rotation2Dd rotation(yaw_delta);
  observer_state_.head<2>() = rotation * observer_state_.head<2>();
  disturbance_.head<2>() = rotation * disturbance_.head<2>();
  previous_input_.head<2>() = rotation * previous_input_.head<2>();
}

/** A source change is not physical acceleration; retain d and the previous applied input. */
void DobController::rebase_horizontal_velocity(const Eigen::Vector2d & velocity) noexcept
{
  observer_state_.head<2>() = disturbance_.head<2>() - parameters_.observer_xy * velocity;
}

bool DobController::set_hover_throttle(const double hover_throttle) noexcept
{
  // ArduPilot 对 MOT_THST_HOVER 的有效约束更窄；这里保留通用 (0, 1) 接口。
  if (!std::isfinite(hover_throttle) || hover_throttle <= 0.0 || hover_throttle >= 1.0) {
    return false;
  }
  parameters_.hover_throttle = hover_throttle;
  return true;
}

/** Validate the switchable gains independently of the velocity and actuator limits. */
bool valid_gain_profile(const ControllerParameters & profile) noexcept
{
  return std::isfinite(profile.wn_xy) && profile.wn_xy > 0.0 &&
    std::isfinite(profile.zeta_xy) && profile.zeta_xy > 0.0 &&
    std::isfinite(profile.wn_z) && profile.wn_z > 0.0 &&
    std::isfinite(profile.zeta_z) && profile.zeta_z > 0.0 &&
    std::isfinite(profile.observer_xy) && profile.observer_xy >= 0.0 &&
    std::isfinite(profile.observer_z) && profile.observer_z >= 0.0;
}

/** Re-express d=q+L*v for continuous switches; otherwise reset only the observer when slew is active. */
bool DobController::set_gain_profile(const ControllerParameters & profile,
  const Eigen::Vector3d * preserve_velocity) noexcept
{
  if (!valid_gain_profile(profile) || (preserve_velocity && !preserve_velocity->allFinite())) {
    return false;
  }
  handover_.reset();
  parameters_.wn_xy = profile.wn_xy;
  parameters_.zeta_xy = profile.zeta_xy;
  parameters_.wn_z = profile.wn_z;
  parameters_.zeta_z = profile.zeta_z;
  parameters_.observer_xy = profile.observer_xy;
  parameters_.observer_z = profile.observer_z;
  if (preserve_velocity) {
    const Eigen::Vector3d gain(parameters_.observer_xy, parameters_.observer_xy, parameters_.observer_z);
    observer_state_ = disturbance_ - gain.cwiseProduct(*preserve_velocity);
    // The observer's next update still needs the acceleration applied before this switch.
  } else {
    // Gain changes reset the observer, but must not restart an active output ramp.
    const Eigen::Vector3d previous_output = previous_input_;
    reset();
    if (parameters_.max_jerk_xy > 0.0 || parameters_.max_jerk_z > 0.0) {
      previous_input_ = previous_output;
    }
  }
  return true;
}

/** Compute PD+DOB and optionally slew its output before attitude/thrust mapping. */
ControlOutput DobController::compute(
  const VehicleKinematics & state,
  const ControlReference & reference,
  const double dt_seconds,
  const bool use_acceleration_feedforward,
  const bool use_output_jerk)
{
  ControlOutput output;
  const auto & along = reference.along_track;
  if (along.active() && (!along.tangent.isUnitary() || !std::isfinite(along.forward_limit) ||
    along.forward_limit < 0. || (along.braking && !std::isfinite(*along.braking)))) {return output;}
  if (!state.position.allFinite() || !state.velocity.allFinite() ||
    !reference.position.allFinite() || !reference.velocity.allFinite() ||
    !reference.acceleration.allFinite() ||
    !std::isfinite(reference.yaw) || !std::isfinite(dt_seconds))
  {
    return output;
  }

  // 控制器允许有限调度抖动，但不会把异常长周期注入观测器。
  const double dt = std::clamp(dt_seconds, 0.001, 0.05);
  const double kp_xy = parameters_.wn_xy * parameters_.wn_xy;
  const double kd_xy = 2.0 * parameters_.zeta_xy * parameters_.wn_xy;
  const double kp_z = parameters_.wn_z * parameters_.wn_z;
  const double kd_z = 2.0 * parameters_.zeta_z * parameters_.wn_z;

  Eigen::Vector3d position_error = reference.position - state.position;
  if (along.active() && along.velocity_only) {
    // 循线修正也不能把沿程位置差带回速度环。
    position_error.head<2>() -= along.tangent * along.tangent.dot(position_error.head<2>());
  }
  const Eigen::Vector3d velocity_error = reference.velocity - state.velocity;
  Eigen::Vector3d nominal;
  nominal.x() = kp_xy * position_error.x() + kd_xy * velocity_error.x();
  nominal.y() = kp_xy * position_error.y() + kd_xy * velocity_error.y();
  nominal.z() = kp_z * position_error.z() + kd_z * velocity_error.z();
  if (use_acceleration_feedforward) {
    // 轨迹控制只比既有位置 PD 多这一项；基线分支保持原数值路径不变。
    nominal += reference.acceleration;
  }

  // 一阶 DOB 的半隐式离散形式与原项目算法一致，并对估计值增加安全限幅。
  const Eigen::Vector3d observer_gain(
    parameters_.observer_xy, parameters_.observer_xy, parameters_.observer_z);
  for (Eigen::Index axis = 0; axis < 3; ++axis) {
    const double gain = observer_gain(axis);
    if (axis == 2 && handover_ && handover_->elapsed == 0.0) {
      const auto & estimate = handover_->estimate;
      previous_input_.z() = estimate.input_z;
      const double matched = nominal.z() - estimate.input_z;
      // 快速制动时前后半窗不一致，允许全窗估计向首拍配平值靠近，避免硬切换。
      const double adjustment = std::clamp(matched - estimate.disturbance_z,
        -estimate.half_spread_z, estimate.half_spread_z);
      disturbance_.z() = std::clamp(estimate.disturbance_z + adjustment,
        -parameters_.max_disturbance, parameters_.max_disturbance);
      // 窗口已估计到当前时刻，不能重复积分上一个周期。
      observer_state_.z() = disturbance_.z() - gain * state.velocity.z();
      handover_->correction = disturbance_.z() - matched;
      continue;
    }
    const double denominator = 1.0 + gain * dt;
    observer_state_(axis) =
      (observer_state_(axis) - gain * gain * dt * state.velocity(axis) -
      gain * previous_input_(axis) * dt) / denominator;
    disturbance_(axis) = std::clamp(
      observer_state_(axis) + gain * state.velocity(axis),
      -parameters_.max_disturbance,
      parameters_.max_disturbance);
  }

  if (along.braking) {
    // 速度源受疑时，不把制动期的测量偏差作为恢复后沿程扰动。保持横向和竖直补偿。
    const auto & axis = along.tangent;
    const double estimate = axis.dot(observer_state_.head<2>()) +
      parameters_.observer_xy * axis.dot(state.velocity.head<2>());
    observer_state_.head<2>() -= axis * estimate;
    disturbance_.head<2>() -= axis * axis.dot(disturbance_.head<2>());
    const double peak = disturbance_.head<2>().cwiseAbs().maxCoeff();
    if (peak > parameters_.max_disturbance) {
      disturbance_.head<2>() *= parameters_.max_disturbance / peak;
    }
  }
  Eigen::Vector3d motion_acceleration = nominal - disturbance_;
  if (handover_) {
    // 仅淡出首拍差额，PD 和 DOB 每拍照常响应；后续限幅与上一输入记录保持生效。
    const double s = handover_->elapsed / kFadeSeconds;
    motion_acceleration.z() += handover_->correction * (1.0 - s * s * (3.0 - 2.0 * s));
    handover_->elapsed += dt;
    if (handover_->elapsed >= kFadeSeconds) {
      handover_.reset();
    }
  }
  const Eigen::Vector2d limited_xy = clamp_norm(
    motion_acceleration.head<2>(), parameters_.max_acceleration_xy);
  motion_acceleration.x() = limited_xy.x();
  motion_acceleration.y() = limited_xy.y();
  motion_acceleration.z() = std::clamp(
    motion_acceleration.z(),
    -parameters_.max_acceleration_z,
    parameters_.max_acceleration_z);

  // The node selects the mode; bypassing the ramp still updates the DOB input below.
  if (use_output_jerk && parameters_.max_jerk_xy > 0.0) {
    motion_acceleration.head<2>() = previous_input_.head<2>() + clamp_norm(
      motion_acceleration.head<2>() - previous_input_.head<2>(), parameters_.max_jerk_xy * dt);
  }
  if (use_output_jerk && parameters_.max_jerk_z > 0.0) {
    const double step = parameters_.max_jerk_z * dt;
    motion_acceleration.z() = previous_input_.z() + std::clamp(
      motion_acceleration.z() - previous_input_.z(), -step, step);
  }

  if (along.active()) {
    // 只限制水平前推量，保留制动和竖直配平。混入 Z 会截断悬停所需的 DOB 补偿。
    const double applied = along.tangent.dot(motion_acceleration.head<2>());
    const double limited = along.braking.value_or(std::min(applied, along.forward_limit));
    motion_acceleration.head<2>() += along.tangent * (limited - applied);
  }

  // 推力方向需包含重力补偿；最小竖直分量和倾角约束防止翻转命令。
  Eigen::Vector3d total_acceleration = motion_acceleration;
  total_acceleration.z() += parameters_.gravity;
  total_acceleration.z() = std::max(
    total_acceleration.z(), parameters_.min_total_acceleration_z);
  const double tilt_limited_xy = total_acceleration.z() * std::tan(parameters_.max_tilt_rad);
  const Eigen::Vector2d attitude_xy = clamp_norm(
    total_acceleration.head<2>(),
    std::min(parameters_.max_acceleration_xy, tilt_limited_xy));
  total_acceleration.x() = attitude_xy.x();
  total_acceleration.y() = attitude_xy.y();
  if (parameters_.max_jerk_xy > 0.0 || parameters_.max_jerk_z > 0.0) {
    // Hard attitude limits take priority; DOB and the next ramp use the issued acceleration.
    motion_acceleration = total_acceleration;
    motion_acceleration.z() -= parameters_.gravity;
  }

  const double acceleration_norm = total_acceleration.norm();
  if (acceleration_norm < kEpsilon || !std::isfinite(acceleration_norm)) {
    return output;
  }

  const Eigen::Vector3d body_z = total_acceleration / acceleration_norm;
  const Eigen::Vector3d yaw_heading(std::cos(reference.yaw), std::sin(reference.yaw), 0.0);
  Eigen::Vector3d body_x = yaw_heading - yaw_heading.dot(body_z) * body_z;
  if (body_x.norm() < kEpsilon) {
    body_x = Eigen::Vector3d::UnitX();
  }
  body_x.normalize();
  Eigen::Vector3d body_y = body_z.cross(body_x);
  if (body_y.norm() < kEpsilon) {
    return output;
  }
  body_y.normalize();
  body_x = body_y.cross(body_z).normalized();

  Eigen::Matrix3d rotation;
  rotation.col(0) = body_x;
  rotation.col(1) = body_y;
  rotation.col(2) = body_z;
  output.attitude = Eigen::Quaterniond(rotation).normalized();

  // 质量在重量与推力中约去；保留原项目分段线性油门映射。
  const double ratio = acceleration_norm / parameters_.gravity;
  if (ratio <= 1.0) {
    output.thrust = parameters_.hover_throttle * ratio;
  } else {
    const double denominator = std::max(parameters_.thrust_ratio - 1.0, kEpsilon);
    output.thrust = parameters_.hover_throttle +
      (1.0 - parameters_.hover_throttle) * (ratio - 1.0) / denominator;
  }
  output.thrust = std::clamp(output.thrust, 0.0, 1.0);
  output.acceleration = motion_acceleration;
  output.mapped_acceleration = total_acceleration;
  output.mapped_acceleration.z() -= parameters_.gravity;
  output.disturbance = disturbance_;
  output.valid = output.attitude.coeffs().allFinite() && std::isfinite(output.thrust);
  previous_input_ = motion_acceleration;
  return output;
}

}  // namespace onboard_control
