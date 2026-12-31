/**
 * @file reference_generator.cpp
 * @brief 四种平移参考与独立于位置距离的统一偏航限速。
 */
#include "onboard_control/reference_generator.hpp"
#include "onboard_control/navigation_frame.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace onboard_control
{
namespace
{

constexpr double kEpsilon = 1.0e-9;  // 浮点完成判定与零长度保护。
constexpr double kPi = 3.14159265358979323846;  // 最短偏航角差的半周边界。
constexpr double kDirectAngleRange = 3.0 * kPi;  // 常规角最多加减一整周，保留半周方向。

/** 极大角先独立规约，避免求差丢掉起始朝向或叠加限速增量时不再前进。 */
double bounded_heading(const double angle)
{
  return std::abs(angle) > kDirectAngleRange ? normalize_angle(angle) : angle;
}

/** 校验需要启用的正数限制。 */
bool finite_positive(const double value)
{
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

/** 旧轨迹仍先按时间采样，再叠加原来的地图修正及其导数。 */
GeneratedReference ReferenceGenerator::advance(const GuidanceInput & input, NavigationReferenceJoin & join)
{
  return join.update(update(input.dt), input.dt);
}

/** 把 XY 模长与 Z 分量限制换算为沿三维航段的标量限制。 */
double path_limit(
  const Eigen::Vector3d & direction,
  const double maximum_xy,
  const double maximum_z)
{
  double limit = std::numeric_limits<double>::infinity();
  const double horizontal = direction.head<2>().norm();
  if (horizontal > kEpsilon) {
    limit = std::min(limit, maximum_xy / horizontal);
  }
  if (std::abs(direction.z()) > kEpsilon) {
    limit = std::min(limit, maximum_z / std::abs(direction.z()));
  }
  return std::isfinite(limit) ? limit : std::min(maximum_xy, maximum_z);
}

namespace
{
/** 保存直线几何，只让派生类规划标量路径进度。 */
class StraightSegmentGenerator : public ReferenceGenerator
{
public:
  /** 平移方法共用同一偏航速率配置。 */
  explicit StraightSegmentGenerator(const double max_yaw_rate)
  : max_yaw_rate_(max_yaw_rate) {}

  /** 新航段从上一输出参考角开始，初始化不消耗控制周期。 */
  void reset_geometry(
    const Eigen::Vector3d & start_position,
    const double start_yaw,
    const Eigen::Vector3d & target_position,
    const double target_yaw)
  {
    start_position_ = start_position;
    target_position_ = target_position;
    const Eigen::Vector3d displacement = target_position - start_position;
    distance_ = displacement.norm();
    if (distance_ > kEpsilon) {
      direction_ = displacement / distance_;
    } else {
      direction_.setZero();
    }
    start_yaw_ = normalize_angle(start_yaw);
    yaw_delta_ = normalize_angle(bounded_heading(target_yaw) - start_yaw_);
    yaw_reference_ = limit_yaw_reference(start_yaw_, start_yaw_ + yaw_delta_, 0.0, max_yaw_rate_);
  }

protected:
  /** 即使平移已结束，原地转向仍须按周期继续推进。 */
  void advance_yaw(const double dt_seconds)
  {
    yaw_reference_ = limit_yaw_reference(
      yaw_reference_.yaw, start_yaw_ + yaw_delta_, dt_seconds, max_yaw_rate_);
  }

  /** 合成平移与偏航参考，两者均结束才允许航点完成。 */
  GeneratedReference make_sample(
    const double path_position,
    const double path_velocity,
    const double path_acceleration,
    const ReferencePhase phase,
    const bool finished) const
  {
    const double bounded_position = std::clamp(path_position, 0.0, distance_);
    GeneratedReference output;
    output.control.position = start_position_ + direction_ * bounded_position;
    output.control.velocity = direction_ * path_velocity;
    output.control.acceleration = direction_ * path_acceleration;
    output.control.yaw = yaw_reference_.yaw;
    output.yaw_rate = yaw_reference_.yaw_rate;
    output.finished = finished && yaw_reference_.finished;
    output.phase = phase == ReferencePhase::kComplete && !output.finished ?
      ReferencePhase::kCruising : phase;
    if (finished) {
      output.control.position = target_position_;
      output.control.velocity.setZero();
      output.control.acceleration.setZero();
    }
    return output;
  }

  Eigen::Vector3d start_position_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d target_position_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d direction_{Eigen::Vector3d::Zero()};
  double distance_{0.0};
  double start_yaw_{0.0};
  double yaw_delta_{0.0};
  double max_yaw_rate_{1.0};
  YawReference yaw_reference_;
};

class StepPositionGenerator final : public StraightSegmentGenerator
{
public:
  using StraightSegmentGenerator::StraightSegmentGenerator;

  void reset(
    const Eigen::Vector3d & start_position,
    const double start_yaw,
    const Eigen::Vector3d & target_position,
    const double target_yaw) override
  {
    reset_geometry(start_position, start_yaw, target_position, target_yaw);
  }

  void request_stop() override {}  // 阶跃参考自身没有行进阶段。

  /** 位置保持阶跃，偏航仍按统一角速率推进。 */
  GeneratedReference update(const double dt_seconds) override
  {
    advance_yaw(dt_seconds);
    return sample();
  }

  GeneratedReference sample() const override
  {
    return make_sample(distance_, 0.0, 0.0, ReferencePhase::kStep, true);
  }
};

class SecondOrderFilterGenerator final : public StraightSegmentGenerator
{
public:
  explicit SecondOrderFilterGenerator(
    const SecondOrderFilterParameters & parameters, const double max_yaw_rate)
  : StraightSegmentGenerator(max_yaw_rate), parameters_(parameters) {}

  void reset(
    const Eigen::Vector3d & start_position,
    const double start_yaw,
    const Eigen::Vector3d & target_position,
    const double target_yaw) override
  {
    reset_geometry(start_position, start_yaw, target_position, target_yaw);
    stopping_ = false;
    path_position_ = 0.0;
    path_velocity_ = 0.0;
    path_acceleration_ = 0.0;
    finished_ = distance_ <= kEpsilon;
    const bool horizontal = direction_.head<2>().norm() > kEpsilon;
    const bool vertical = std::abs(direction_.z()) > kEpsilon;
    natural_frequency_ = horizontal ? parameters_.wn_xy : parameters_.wn_z;
    damping_ratio_ = horizontal ? parameters_.zeta_xy : parameters_.zeta_z;
    if (horizontal && vertical) {
      natural_frequency_ = std::min(parameters_.wn_xy, parameters_.wn_z);
      damping_ratio_ = std::max(parameters_.zeta_xy, parameters_.zeta_z);
    }
    max_velocity_ = path_limit(
      direction_, parameters_.max_velocity_xy, parameters_.max_velocity_z);
    max_acceleration_ = path_limit(
      direction_, parameters_.max_acceleration_xy, parameters_.max_acceleration_z);
  }

  GeneratedReference update(const double dt_seconds) override
  {
    advance_yaw(dt_seconds);
    if (finished_) {
      return sample();
    }
    const double dt = std::clamp(dt_seconds, 0.0, 0.05);
    if (stopping_) {
      // 从滤波器当前速度限加速度制动，末周期只积分至停车时刻。
      const double time = std::min(dt, path_velocity_ / max_acceleration_);
      path_position_ += time * (path_velocity_ - 0.5 * max_acceleration_ * time);
      path_velocity_ = std::max(0., path_velocity_ - max_acceleration_ * time);
      path_acceleration_ = -max_acceleration_;
      finished_ = path_velocity_ <= kEpsilon || path_position_ >= distance_;
      return sample();
    }
    const double error = distance_ - path_position_;
    path_acceleration_ = natural_frequency_ * natural_frequency_ * error -
      2.0 * damping_ratio_ * natural_frequency_ * path_velocity_;
    path_acceleration_ = std::clamp(
      path_acceleration_, -max_acceleration_, max_acceleration_);
    const double previous_velocity = path_velocity_;
    path_velocity_ = std::clamp(
      path_velocity_ + path_acceleration_ * dt, 0.0, max_velocity_);
    if (parameters_.use_limited_acceleration && dt > 0.) {
      path_acceleration_ = (path_velocity_ - previous_velocity) / dt;
    }
    path_position_ += path_velocity_ * dt;
    if (path_position_ >= distance_ ||
      (distance_ - path_position_ <= parameters_.completion_position_tolerance &&
      path_velocity_ <= parameters_.completion_velocity_tolerance))
    {
      path_position_ = distance_;
      path_velocity_ = 0.0;
      path_acceleration_ = 0.0;
      finished_ = true;
    }
    return sample();
  }

  void request_stop() override
  {
    if (finished_ || stopping_) {return;}
    stopping_ = true;
    distance_ = std::min(distance_, path_position_ +
      0.5 * path_velocity_ * path_velocity_ / max_acceleration_);
    target_position_ = start_position_ + direction_ * distance_;
  }

  GeneratedReference sample() const override
  {
    return make_sample(
      path_position_, path_velocity_, path_acceleration_,
      finished_ ? ReferencePhase::kComplete :
      (stopping_ ? ReferencePhase::kDecelerating : ReferencePhase::kFiltering),
      finished_);
  }

private:
  SecondOrderFilterParameters parameters_;
  double natural_frequency_{1.0};
  double damping_ratio_{1.0};
  double max_velocity_{0.0};
  double max_acceleration_{0.0};
  double path_position_{0.0};
  double path_velocity_{0.0};
  double path_acceleration_{0.0};
  bool finished_{true}, stopping_{false};
};

class TrapezoidalProfileGenerator final : public StraightSegmentGenerator
{
public:
  explicit TrapezoidalProfileGenerator(
    const TrapezoidalProfileParameters & parameters, const double max_yaw_rate)
  : StraightSegmentGenerator(max_yaw_rate), parameters_(parameters) {}

  void reset(
    const Eigen::Vector3d & start_position,
    const double start_yaw,
    const Eigen::Vector3d & target_position,
    const double target_yaw) override
  {
    reset_geometry(start_position, start_yaw, target_position, target_yaw);
    elapsed_ = 0.0;
    max_acceleration_ = path_limit(
      direction_, parameters_.max_acceleration_xy, parameters_.max_acceleration_z);
    max_deceleration_ = path_limit(
      direction_, parameters_.max_deceleration_xy, parameters_.max_deceleration_z);
    peak_velocity_ = path_limit(
      direction_, parameters_.max_velocity_xy, parameters_.max_velocity_z);
    const double full_speed_distance = peak_velocity_ * peak_velocity_ *
      (0.5 / max_acceleration_ + 0.5 / max_deceleration_);
    if (distance_ < full_speed_distance) {
      peak_velocity_ = std::sqrt(
        2.0 * distance_ * max_acceleration_ * max_deceleration_ /
        (max_acceleration_ + max_deceleration_));
    }
    acceleration_time_ = peak_velocity_ / max_acceleration_;
    deceleration_time_ = peak_velocity_ / max_deceleration_;
    acceleration_distance_ = 0.5 * peak_velocity_ * acceleration_time_;
    deceleration_distance_ = 0.5 * peak_velocity_ * deceleration_time_;
    cruise_distance_ = std::max(0.0, distance_ - acceleration_distance_ - deceleration_distance_);
    cruise_time_ = peak_velocity_ > kEpsilon ? cruise_distance_ / peak_velocity_ : 0.0;
    total_time_ = acceleration_time_ + cruise_time_ + deceleration_time_;
  }

  GeneratedReference update(const double dt_seconds) override
  {
    advance_yaw(dt_seconds);
    elapsed_ = std::min(total_time_, elapsed_ + std::clamp(dt_seconds, 0.0, 0.05));
    return sample();
  }

  /** 裁掉尚未行驶的加速、匀速段，沿用原减速度。 */
  void request_stop() override
  {
    if (elapsed_ >= acceleration_time_ + cruise_time_) {return;}
    acceleration_time_ = std::min(acceleration_time_, elapsed_);
    peak_velocity_ = max_acceleration_ * acceleration_time_;
    acceleration_distance_ = 0.5 * peak_velocity_ * acceleration_time_;
    cruise_time_ = elapsed_ - acceleration_time_;
    cruise_distance_ = peak_velocity_ * cruise_time_;
    deceleration_time_ = peak_velocity_ / max_deceleration_;
    deceleration_distance_ = 0.5 * peak_velocity_ * deceleration_time_;
    total_time_ = elapsed_ + deceleration_time_;
    distance_ = acceleration_distance_ + cruise_distance_ + deceleration_distance_;
    target_position_ = start_position_ + direction_ * distance_;
  }

  GeneratedReference sample() const override
  {
    if (distance_ <= kEpsilon || elapsed_ >= total_time_ - kEpsilon) {
      return make_sample(distance_, 0.0, 0.0, ReferencePhase::kComplete, true);
    }
    if (elapsed_ < acceleration_time_) {
      const double velocity = max_acceleration_ * elapsed_;
      const double position = 0.5 * max_acceleration_ * elapsed_ * elapsed_;
      return make_sample(
        position, velocity, max_acceleration_, ReferencePhase::kAccelerating, false);
    }
    if (elapsed_ < acceleration_time_ + cruise_time_) {
      const double cruise_elapsed = elapsed_ - acceleration_time_;
      return make_sample(
        acceleration_distance_ + peak_velocity_ * cruise_elapsed,
        peak_velocity_, 0.0, ReferencePhase::kCruising, false);
    }
    const double deceleration_elapsed = elapsed_ - acceleration_time_ - cruise_time_;
    const double velocity = peak_velocity_ - max_deceleration_ * deceleration_elapsed;
    const double position = acceleration_distance_ + cruise_distance_ +
      peak_velocity_ * deceleration_elapsed -
      0.5 * max_deceleration_ * deceleration_elapsed * deceleration_elapsed;
    return make_sample(
      position, std::max(0.0, velocity), -max_deceleration_,
      ReferencePhase::kDecelerating, false);
  }

private:
  TrapezoidalProfileParameters parameters_;
  double elapsed_{0.0};
  double max_acceleration_{0.0};
  double max_deceleration_{0.0};
  double peak_velocity_{0.0};
  double acceleration_time_{0.0};
  double cruise_time_{0.0};
  double deceleration_time_{0.0};
  double acceleration_distance_{0.0};
  double cruise_distance_{0.0};
  double deceleration_distance_{0.0};
  double total_time_{0.0};
};

struct TransitionShape
{
  double jerk_time{0.0};
  double constant_acceleration_time{0.0};
  double peak_acceleration{0.0};

  double total_time() const {return 2.0 * jerk_time + constant_acceleration_time;}
};

TransitionShape transition_shape(
  const double velocity_change,
  const double acceleration_limit,
  const double jerk_limit)
{
  TransitionShape shape;
  const double full_acceleration_velocity = acceleration_limit * acceleration_limit / jerk_limit;
  if (velocity_change >= full_acceleration_velocity) {
    shape.jerk_time = acceleration_limit / jerk_limit;
    shape.constant_acceleration_time = velocity_change / acceleration_limit - shape.jerk_time;
    shape.peak_acceleration = acceleration_limit;
  } else if (velocity_change > kEpsilon) {
    shape.jerk_time = std::sqrt(velocity_change / jerk_limit);
    shape.peak_acceleration = jerk_limit * shape.jerk_time;
  }
  return shape;
}

double transition_distance(
  const double velocity,
  const double acceleration_limit,
  const double deceleration_limit,
  const double jerk_limit)
{
  const TransitionShape accelerating = transition_shape(
    velocity, acceleration_limit, jerk_limit);
  const TransitionShape decelerating = transition_shape(
    velocity, deceleration_limit, jerk_limit);
  return 0.5 * velocity * (accelerating.total_time() + decelerating.total_time());
}

class JerkLimitedSCurveGenerator final : public StraightSegmentGenerator
{
public:
  explicit JerkLimitedSCurveGenerator(
    const JerkLimitedSCurveParameters & parameters, const double max_yaw_rate)
  : StraightSegmentGenerator(max_yaw_rate), parameters_(parameters) {}

  void reset(
    const Eigen::Vector3d & start_position,
    const double start_yaw,
    const Eigen::Vector3d & target_position,
    const double target_yaw) override
  {
    reset_geometry(start_position, start_yaw, target_position, target_yaw);
    elapsed_ = 0.0;
    phases_.clear();
    const double acceleration_limit = path_limit(
      direction_, parameters_.max_acceleration_xy, parameters_.max_acceleration_z);
    const double deceleration_limit = path_limit(
      direction_, parameters_.max_deceleration_xy, parameters_.max_deceleration_z);
    const double jerk_limit = path_limit(
      direction_, parameters_.max_jerk_xy, parameters_.max_jerk_z);
    double peak_velocity = path_limit(
      direction_, parameters_.max_velocity_xy, parameters_.max_velocity_z);

    if (transition_distance(
        peak_velocity, acceleration_limit, deceleration_limit, jerk_limit) > distance_)
    {
      double low = 0.0;
      double high = peak_velocity;
      // 60 次只在航段切换执行，双精度收敛远超毫米级参考需求。
      for (int iteration = 0; iteration < 60; ++iteration) {
        const double middle = 0.5 * (low + high);
        if (transition_distance(
            middle, acceleration_limit, deceleration_limit, jerk_limit) <= distance_)
        {
          low = middle;
        } else {
          high = middle;
        }
      }
      peak_velocity = low;
    }

    const TransitionShape accelerating = transition_shape(
      peak_velocity, acceleration_limit, jerk_limit);
    const TransitionShape decelerating = transition_shape(
      peak_velocity, deceleration_limit, jerk_limit);
    const double shaped_distance = 0.5 * peak_velocity *
      (accelerating.total_time() + decelerating.total_time());
    const double cruise_time = peak_velocity > kEpsilon ?
      std::max(0.0, distance_ - shaped_distance) / peak_velocity : 0.0;

    add_phase(accelerating.jerk_time, jerk_limit, ReferencePhase::kAccelerating);
    add_phase(
      accelerating.constant_acceleration_time, 0.0, ReferencePhase::kAccelerating);
    add_phase(accelerating.jerk_time, -jerk_limit, ReferencePhase::kAccelerating);
    add_phase(cruise_time, 0.0, ReferencePhase::kCruising);
    add_phase(decelerating.jerk_time, -jerk_limit, ReferencePhase::kDecelerating);
    add_phase(
      decelerating.constant_acceleration_time, 0.0, ReferencePhase::kDecelerating);
    add_phase(decelerating.jerk_time, jerk_limit, ReferencePhase::kDecelerating);
    total_time_ = phases_.empty() ? 0.0 :
      phases_.back().start_time + phases_.back().duration;
  }

  GeneratedReference update(const double dt_seconds) override
  {
    advance_yaw(dt_seconds);
    elapsed_ = std::min(total_time_, elapsed_ + std::clamp(dt_seconds, 0.0, 0.05));
    return sample();
  }

  GeneratedReference sample() const override
  {
    if (distance_ <= kEpsilon || elapsed_ >= total_time_ - kEpsilon) {
      return make_sample(distance_, 0.0, 0.0, ReferencePhase::kComplete, true);
    }
    for (const Phase & phase : phases_) {
      if (elapsed_ <= phase.start_time + phase.duration + kEpsilon) {
        const double time = std::clamp(elapsed_ - phase.start_time, 0.0, phase.duration);
        const double acceleration = phase.start_acceleration + phase.jerk * time;
        const double velocity = phase.start_velocity + phase.start_acceleration * time +
          0.5 * phase.jerk * time * time;
        const double position = phase.start_position + phase.start_velocity * time +
          0.5 * phase.start_acceleration * time * time +
          phase.jerk * time * time * time / 6.0;
        return make_sample(position, velocity, acceleration, phase.phase, false);
      }
    }
    return make_sample(distance_, 0.0, 0.0, ReferencePhase::kComplete, true);
  }

  /** 截断未执行曲线，先按原 jerk 卸去正加速度，再拼接原减速半程。 */
  void request_stop() override
  {
    const auto current = sample();
    if (current.finished || current.phase == ReferencePhase::kDecelerating) {return;}
    const double jerk = path_limit(direction_, parameters_.max_jerk_xy, parameters_.max_jerk_z);
    const double decel = path_limit(
      direction_, parameters_.max_deceleration_xy, parameters_.max_deceleration_z);
    const double acceleration = std::max(0., direction_.dot(current.control.acceleration));
    const double ramp = acceleration / jerk;
    const double speed = direction_.dot(current.control.velocity);
    const double peak = speed + 0.5 * acceleration * ramp;
    const auto brake = transition_shape(peak, decel, jerk);
    const double position = direction_.dot(current.control.position - start_position_);
    const double stop = position + ramp * (speed + acceleration * ramp / 3.) +
      0.5 * peak * brake.total_time();
    if (stop >= distance_) {return;}
    distance_ = stop;
    target_position_ = start_position_ + direction_ * distance_;
    while (!phases_.empty() && phases_.back().start_time >= elapsed_) {phases_.pop_back();}
    if (!phases_.empty()) {phases_.back().duration = elapsed_ - phases_.back().start_time;}
    add_phase(ramp, -jerk, ReferencePhase::kDecelerating);
    add_phase(brake.jerk_time, -jerk, ReferencePhase::kDecelerating);
    add_phase(brake.constant_acceleration_time, 0., ReferencePhase::kDecelerating);
    add_phase(brake.jerk_time, jerk, ReferencePhase::kDecelerating);
    total_time_ = elapsed_ + ramp + brake.total_time();
  }

private:
  struct Phase
  {
    double start_time{0.0};
    double duration{0.0};
    double jerk{0.0};
    double start_position{0.0};
    double start_velocity{0.0};
    double start_acceleration{0.0};
    ReferencePhase phase{ReferencePhase::kIdle};
  };

  void add_phase(
    const double duration,
    const double jerk,
    const ReferencePhase reference_phase)
  {
    if (duration <= kEpsilon) {
      return;
    }
    Phase phase;
    phase.duration = duration;
    phase.jerk = jerk;
    phase.phase = reference_phase;
    if (!phases_.empty()) {
      const Phase & previous = phases_.back();
      phase.start_time = previous.start_time + previous.duration;
      const double time = previous.duration;
      phase.start_acceleration = previous.start_acceleration + previous.jerk * time;
      phase.start_velocity = previous.start_velocity + previous.start_acceleration * time +
        0.5 * previous.jerk * time * time;
      phase.start_position = previous.start_position + previous.start_velocity * time +
        0.5 * previous.start_acceleration * time * time +
        previous.jerk * time * time * time / 6.0;
    }
    phases_.push_back(phase);
  }

  JerkLimitedSCurveParameters parameters_;
  std::vector<Phase> phases_;
  double elapsed_{0.0};
  double total_time_{0.0};
};

}  // namespace

/** 保留常规输入的半周方向，避免极大角度反复减去整周而不再变化。 */
double normalize_angle(double angle)
{
  if (!std::isfinite(angle)) {return std::numeric_limits<double>::quiet_NaN();}
  // 远超一周时交给数学库精确规约，不能用低精度整周余数代替原始朝向。
  if (std::abs(angle) > kDirectAngleRange) {return std::atan2(std::sin(angle), std::cos(angle));}
  if (angle > kPi) {return angle - 2.0 * kPi;}
  if (angle < -kPi) {return angle + 2.0 * kPi;}
  return angle;
}

/** 约束实际角增量，同时回报对应角速率与偏航完成状态。 */
YawReference limit_yaw_reference(
  const double previous_yaw, const double target_yaw,
  const double dt_seconds, const double max_yaw_rate)
{
  const double dt = std::clamp(dt_seconds, 0.0, 0.05);
  const double previous = bounded_heading(previous_yaw);
  const double difference = normalize_angle(bounded_heading(target_yaw) - previous);
  const double step = std::clamp(difference, -max_yaw_rate * dt, max_yaw_rate * dt);
  return {normalize_angle(previous + step), dt > 0.0 ? step / dt : 0.0,
    std::abs(difference - step) <= kEpsilon};
}

bool valid_reference_generator_parameters(
  const ReferenceGeneratorParameters & parameters) noexcept
{
  const auto & filter = parameters.second_order;
  const auto & trapezoidal = parameters.trapezoidal;
  const auto & s_curve = parameters.s_curve;
  const std::array<double, 25> values{{
    parameters.max_yaw_rate,
    filter.wn_xy, filter.zeta_xy, filter.wn_z, filter.zeta_z,
    filter.max_velocity_xy, filter.max_velocity_z,
    filter.max_acceleration_xy, filter.max_acceleration_z,
    filter.completion_position_tolerance, filter.completion_velocity_tolerance,
    trapezoidal.max_velocity_xy, trapezoidal.max_velocity_z,
    trapezoidal.max_acceleration_xy, trapezoidal.max_acceleration_z,
    trapezoidal.max_deceleration_xy, trapezoidal.max_deceleration_z,
    s_curve.max_velocity_xy, s_curve.max_velocity_z,
    s_curve.max_acceleration_xy, s_curve.max_acceleration_z,
    s_curve.max_deceleration_xy, s_curve.max_deceleration_z,
    s_curve.max_jerk_xy, s_curve.max_jerk_z,
  }};
  return std::all_of(values.begin(), values.end(), finite_positive);
}

std::unique_ptr<ReferenceGenerator> make_reference_generator(
  const ReferenceGeneratorType type,
  const ReferenceGeneratorParameters & parameters)
{
  if (!valid_reference_generator_parameters(parameters)) {
    throw std::invalid_argument("航点参考生成参数必须为有限正数");
  }
  switch (type) {
    case ReferenceGeneratorType::kStepPosition:
      return std::make_unique<StepPositionGenerator>(parameters.max_yaw_rate);
    case ReferenceGeneratorType::kSecondOrderFilter:
      return std::make_unique<SecondOrderFilterGenerator>(parameters.second_order, parameters.max_yaw_rate);
    case ReferenceGeneratorType::kTrapezoidalProfile:
      return std::make_unique<TrapezoidalProfileGenerator>(parameters.trapezoidal, parameters.max_yaw_rate);
    case ReferenceGeneratorType::kJerkLimitedSCurve:
      return std::make_unique<JerkLimitedSCurveGenerator>(parameters.s_curve, parameters.max_yaw_rate);
    default:
      throw std::invalid_argument("未知航点参考生成方法");
  }
}

}  // namespace onboard_control
