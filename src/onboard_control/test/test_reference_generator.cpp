/**
 * @file test_reference_generator.cpp
 * @brief 平移限额、统一偏航限速与原地/短航段参考完成判定。
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "onboard_control/line_reference.hpp"
#include "onboard_control/reference_generator.hpp"
#include "onboard_control/tag_search.hpp"

namespace onboard_control
{
namespace
{

/** 以实际 100 Hz 周期运行一段参考，直到生成器报告完成。 */
std::vector<GeneratedReference> run_segment(
  ReferenceGenerator & generator,
  const Eigen::Vector3d & target,
  const double maximum_seconds = 120.0)
{
  generator.reset(Eigen::Vector3d::Zero(), 0.0, target, 0.0);
  std::vector<GeneratedReference> samples;
  for (int index = 0; index < static_cast<int>(maximum_seconds * 100.0); ++index) {
    samples.push_back(generator.update(0.01));
    if (samples.back().finished) {
      break;
    }
  }
  return samples;
}

}  // namespace

/** 半周沿用原方向，大角只送入纯函数及离线参考生成器。 */
TEST(ReferenceGenerator, YawReductionPreservesHeadingAcrossTheFiniteRange)
{
  const double pi = std::acos(-1.0);
  const auto zero = Eigen::Vector3d::Zero();
  for (double sign : {-1., 1.}) {
    EXPECT_DOUBLE_EQ(normalize_angle(sign * pi), sign * pi);
    EXPECT_DOUBLE_EQ(normalize_angle(sign * 3. * pi), sign * pi);
    EXPECT_TRUE(std::isnan(normalize_angle(sign * std::numeric_limits<double>::infinity())));
    for (double angle : {sign * 1.e17, sign * std::numeric_limits<double>::max()}) {
      const double reduced = normalize_angle(angle);
      ASSERT_LE(std::abs(reduced), pi);
      EXPECT_NEAR(std::sin(reduced), std::sin(angle), 1.e-15);
      EXPECT_NEAR(std::cos(reduced), std::cos(angle), 1.e-15);
      // 非零起点不能在大角减法中丢失，逐拍限速也必须收敛。
      const double start = 0.75;
      auto limited = limit_yaw_reference(start, angle, .01, 1.);
      for (int tick = 0; !limited.finished && tick < 1000; ++tick) {
        limited = limit_yaw_reference(limited.yaw, angle, .01, 1.);
      }
      EXPECT_TRUE(limited.finished);
      EXPECT_NEAR(limited.yaw, reduced, 1.e-9);
      for (double initial : {0., start}) {
        for (int method = 0; method < 4; ++method) {
          auto generator = make_reference_generator(static_cast<ReferenceGeneratorType>(method), {});
          generator->reset(zero, initial, zero, angle);
          auto sample = generator->sample();
          for (int tick = 0; !sample.finished && tick < 1000; ++tick) {
            sample = generator->update(.01);
            ASSERT_TRUE(std::isfinite(sample.control.yaw));
          }
          EXPECT_TRUE(sample.finished);
          EXPECT_NEAR(sample.control.yaw, reduced, 1.e-9);
        }
      }
    }
  }
  EXPECT_TRUE(std::isnan(normalize_angle(std::numeric_limits<double>::quiet_NaN())));
}

TEST(ReferenceGenerator, StepPositionPreservesPositionStepWhileYawSlews)
{
  ReferenceGeneratorParameters parameters;
  auto generator = make_reference_generator(
    ReferenceGeneratorType::kStepPosition, parameters);
  generator->reset(
    Eigen::Vector3d(1.0, 2.0, 3.0), 0.2,
    Eigen::Vector3d(8.0, -1.0, 4.0), -0.3);

  const GeneratedReference output = generator->sample();
  EXPECT_FALSE(output.finished);
  EXPECT_EQ(output.phase, ReferencePhase::kStep);
  EXPECT_TRUE(output.control.position.isApprox(Eigen::Vector3d(8.0, -1.0, 4.0)));
  EXPECT_DOUBLE_EQ(output.control.velocity.norm(), 0.0);
  EXPECT_DOUBLE_EQ(output.control.acceleration.norm(), 0.0);
  EXPECT_DOUBLE_EQ(output.control.yaw, 0.2);
}

TEST(ReferenceGenerator, AllMethodsBoundYawForStationaryAndShortSegments)
{
  ReferenceGeneratorParameters parameters;
  parameters.max_yaw_rate = 0.7;
  const double pi = std::acos(-1.0);
  for (int method = 0; method < 4; ++method) {
    for (double distance : {0.0, 0.01, 1.0}) {
      SCOPED_TRACE(::testing::Message() << "method=" << method << ", distance=" << distance);
      auto generator = make_reference_generator(static_cast<ReferenceGeneratorType>(method), parameters);
      const Eigen::Vector3d target(distance, 0.0, 0.0);
      generator->reset(Eigen::Vector3d::Zero(), 0.0, target, pi);
      auto sample = generator->sample();
      EXPECT_DOUBLE_EQ(sample.control.yaw, 0.0);
      EXPECT_FALSE(sample.finished);
      double previous_yaw = sample.control.yaw;
      double elapsed = 0.0;
      for (int tick = 0; tick < 12000 && !sample.finished; ++tick) {
        sample = generator->update(0.01);
        elapsed += 0.01;
        const double delta = std::remainder(sample.control.yaw - previous_yaw, 2.0 * pi);
        EXPECT_LE(std::abs(delta), parameters.max_yaw_rate * 0.01 + 1.0e-12);
        EXPECT_NEAR(sample.yaw_rate, delta / 0.01, 1.0e-10);
        if (elapsed < pi / parameters.max_yaw_rate - 1.0e-9) {
          EXPECT_FALSE(sample.finished);
        }
        previous_yaw = sample.control.yaw;
      }
      EXPECT_TRUE(sample.finished);
      EXPECT_TRUE(sample.control.position.isApprox(target));
      EXPECT_NEAR(std::remainder(sample.control.yaw - pi, 2.0 * pi), 0.0, 1.0e-9);
    }
  }
}

TEST(ReferenceGenerator, YawUsesShortestPathAndContinuesFromLastOutput)
{
  ReferenceGeneratorParameters parameters;
  const double pi = std::acos(-1.0);
  for (int method = 0; method < 4; ++method) {
    auto generator = make_reference_generator(static_cast<ReferenceGeneratorType>(method), parameters);
    const double start = 179.0 * pi / 180.0;
    generator->reset(Eigen::Vector3d::Zero(), start, Eigen::Vector3d::Zero(), -start);
    EXPECT_DOUBLE_EQ(generator->update(0.0).control.yaw, start);
    const auto first = generator->update(0.01);
    EXPECT_NEAR(first.yaw_rate, parameters.max_yaw_rate, 1.0e-12);
    generator->reset(Eigen::Vector3d::Zero(), first.control.yaw, Eigen::Vector3d::Zero(), 0.0);
    EXPECT_DOUBLE_EQ(generator->sample().control.yaw, first.control.yaw);
    EXPECT_NEAR(generator->update(0.01).yaw_rate, -parameters.max_yaw_rate, 1.0e-12);
  }
}

TEST(ReferenceGenerator, CommonYawLimiterBoundsJoinedHeadingAndValidatesRate)
{
  const auto waiting = limit_yaw_reference(0.0, 0.2, 0.01, 1.0);
  EXPECT_NEAR(waiting.yaw, 0.01, 1.0e-12);
  EXPECT_DOUBLE_EQ(waiting.yaw_rate, 1.0);
  EXPECT_FALSE(waiting.finished);
  const auto stationary = limit_yaw_reference(waiting.yaw, 0.2, 0.0, 1.0);
  EXPECT_DOUBLE_EQ(stationary.yaw, waiting.yaw);
  EXPECT_DOUBLE_EQ(stationary.yaw_rate, 0.0);
  EXPECT_FALSE(stationary.finished);
  const auto arrived = limit_yaw_reference(0.195, 0.2, 0.01, 1.0);
  EXPECT_NEAR(arrived.yaw, 0.2, 1.0e-12);
  EXPECT_TRUE(arrived.finished);
  ReferenceGeneratorParameters parameters;
  for (double rate : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
    parameters.max_yaw_rate = rate;
    EXPECT_FALSE(valid_reference_generator_parameters(parameters));
  }
}

TEST(ReferenceGenerator, TrapezoidalProfileHasBoundedLongCruise)
{
  ReferenceGeneratorParameters parameters;
  auto generator = make_reference_generator(
    ReferenceGeneratorType::kTrapezoidalProfile, parameters);
  const auto samples = run_segment(*generator, Eigen::Vector3d(5.0, 0.0, 0.0));

  ASSERT_FALSE(samples.empty());
  ASSERT_TRUE(samples.back().finished);
  EXPECT_TRUE(samples.back().control.position.isApprox(Eigen::Vector3d(5.0, 0.0, 0.0)));
  double maximum_velocity = 0.0;
  int cruise_samples = 0;
  for (const auto & sample : samples) {
    maximum_velocity = std::max(maximum_velocity, sample.control.velocity.norm());
    cruise_samples += sample.phase == ReferencePhase::kCruising ? 1 : 0;
  }
  EXPECT_LE(maximum_velocity, parameters.trapezoidal.max_velocity_xy + 1.0e-9);
  EXPECT_GT(cruise_samples, 500);
}

TEST(ReferenceGenerator, FourMetreCruiseReachesTheLimitBetweenStatusSamples)
{
  // 4 m 短航段只有约 71 ms 匀速，直接按 100 Hz 逐拍检查，不能靠 10 Hz 状态碰巧采到。
  ReferenceGeneratorParameters parameters;
  auto & profile = parameters.trapezoidal;
  profile.max_velocity_xy = 1.0;
  profile.max_acceleration_xy = 0.35;
  profile.max_deceleration_xy = 0.20;
  auto generator = make_reference_generator(
    ReferenceGeneratorType::kTrapezoidalProfile, parameters);
  const auto samples = run_segment(*generator, Eigen::Vector3d(4.0, 0.0, 0.0));
  ASSERT_FALSE(samples.empty());
  ASSERT_TRUE(samples.back().finished);
  const double start = 1.0 / profile.max_acceleration_xy;
  const double end = 4.0 + start * 0.5 - 0.5 / profile.max_deceleration_xy;
  int cruise_samples = 0;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const double t = (i + 1) * 0.01;
    EXPECT_LE(samples[i].control.velocity.x(), 1.0 + 1.0e-9);
    if (t >= start && t <= end) {
      EXPECT_EQ(samples[i].phase, ReferencePhase::kCruising);
      EXPECT_NEAR(samples[i].control.velocity.x(), 1.0, 1.0e-6);
    }
    cruise_samples += samples[i].phase == ReferencePhase::kCruising ? 1 : 0;
  }
  EXPECT_EQ(cruise_samples, 7);
}

TEST(ReferenceGenerator, JerkLimitedSCurveBoundsVelocityAccelerationAndJerk)
{
  ReferenceGeneratorParameters parameters;
  auto generator = make_reference_generator(
    ReferenceGeneratorType::kJerkLimitedSCurve, parameters);
  const auto samples = run_segment(*generator, Eigen::Vector3d(5.0, 0.0, 0.0));

  ASSERT_GT(samples.size(), 10U);
  ASSERT_TRUE(samples.back().finished);
  int cruise_samples = 0;
  double maximum_velocity = 0.0;
  double maximum_acceleration = 0.0;
  double maximum_jerk = 0.0;
  for (std::size_t index = 0; index < samples.size(); ++index) {
    const auto & sample = samples[index];
    maximum_velocity = std::max(maximum_velocity, sample.control.velocity.norm());
    maximum_acceleration = std::max(
      maximum_acceleration, sample.control.acceleration.norm());
    cruise_samples += sample.phase == ReferencePhase::kCruising ? 1 : 0;
    if (index > 0 && !sample.finished) {
      maximum_jerk = std::max(
        maximum_jerk,
        (sample.control.acceleration - samples[index - 1].control.acceleration).norm() /
        0.01);
    }
  }
  EXPECT_LE(maximum_velocity, parameters.s_curve.max_velocity_xy + 1.0e-8);
  EXPECT_LE(
    maximum_acceleration,
    std::max(
      parameters.s_curve.max_acceleration_xy,
      parameters.s_curve.max_deceleration_xy) + 1.0e-8);
  EXPECT_LE(maximum_jerk, parameters.s_curve.max_jerk_xy + 1.0e-6);
  EXPECT_GT(cruise_samples, 500);
}

TEST(ReferenceGenerator, JerkLimitedSCurveShortSegmentLowersPeakVelocity)
{
  ReferenceGeneratorParameters parameters;
  auto generator = make_reference_generator(
    ReferenceGeneratorType::kJerkLimitedSCurve, parameters);
  const auto samples = run_segment(*generator, Eigen::Vector3d(0.05, 0.0, 0.0));

  ASSERT_FALSE(samples.empty());
  ASSERT_TRUE(samples.back().finished);
  double maximum_velocity = 0.0;
  for (const auto & sample : samples) {
    maximum_velocity = std::max(maximum_velocity, sample.control.velocity.norm());
  }
  EXPECT_LT(maximum_velocity, parameters.s_curve.max_velocity_xy);
  EXPECT_TRUE(samples.back().control.position.isApprox(Eigen::Vector3d(0.05, 0.0, 0.0)));
}

TEST(ReferenceGenerator, MixedXyzSegmentsRespectIndependentHorizontalAndVerticalLimits)
{
  ReferenceGeneratorParameters parameters;
  // 与 run_segment 的 100 Hz 更新保持一致，用于计算相邻样本的 jerk。
  constexpr double sample_seconds = 0.01;
  for (int method = 1; method < 4; ++method) {
    for (double height : {-1.5, 1.5}) {
      SCOPED_TRACE(::testing::Message() << "method=" << method << ", height=" << height);
      const Eigen::Vector3d target(1.2, -1.6, height);
      auto generator = make_reference_generator(
        static_cast<ReferenceGeneratorType>(method), parameters);
      const auto samples = run_segment(*generator, target);
      ASSERT_FALSE(samples.empty());
      ASSERT_TRUE(samples.back().finished);
      EXPECT_TRUE(samples.back().control.position.isApprox(target));
      const double velocity_xy = method == 1 ? parameters.second_order.max_velocity_xy :
        method == 2 ? parameters.trapezoidal.max_velocity_xy : parameters.s_curve.max_velocity_xy;
      const double velocity_z = method == 1 ? parameters.second_order.max_velocity_z :
        method == 2 ? parameters.trapezoidal.max_velocity_z : parameters.s_curve.max_velocity_z;
      const double acceleration_xy = method == 1 ? parameters.second_order.max_acceleration_xy :
        method == 2 ? std::max(parameters.trapezoidal.max_acceleration_xy,
          parameters.trapezoidal.max_deceleration_xy) :
        std::max(parameters.s_curve.max_acceleration_xy, parameters.s_curve.max_deceleration_xy);
      const double acceleration_z = method == 1 ? parameters.second_order.max_acceleration_z :
        method == 2 ? std::max(parameters.trapezoidal.max_acceleration_z,
          parameters.trapezoidal.max_deceleration_z) :
        std::max(parameters.s_curve.max_acceleration_z, parameters.s_curve.max_deceleration_z);
      for (std::size_t index = 0; index < samples.size(); ++index) {
        const auto & control = samples[index].control;
        EXPECT_LE(control.velocity.head<2>().norm(), velocity_xy + 1.0e-8);
        EXPECT_LE(std::abs(control.velocity.z()), velocity_z + 1.0e-8);
        EXPECT_LE(control.acceleration.head<2>().norm(), acceleration_xy + 1.0e-8);
        EXPECT_LE(std::abs(control.acceleration.z()), acceleration_z + 1.0e-8);
        EXPECT_NEAR(control.position.cross(target).norm(), 0.0, 1.0e-8);
        if (method == 3 && index > 0 && !samples[index].finished) {
          const auto jerk = (control.acceleration - samples[index - 1].control.acceleration) /
            sample_seconds;
          EXPECT_LE(jerk.head<2>().norm(), parameters.s_curve.max_jerk_xy + 1.0e-6);
          EXPECT_LE(std::abs(jerk.z()), parameters.s_curve.max_jerk_z + 1.0e-6);
        }
      }
    }
  }
}

TEST(ReferenceGenerator, SecondOrderFilterConvergesWithinIndependentLimits)
{
  ReferenceGeneratorParameters parameters;
  auto generator = make_reference_generator(
    ReferenceGeneratorType::kSecondOrderFilter, parameters);
  const auto samples = run_segment(*generator, Eigen::Vector3d(3.0, 0.0, 0.0));

  ASSERT_FALSE(samples.empty());
  ASSERT_TRUE(samples.back().finished);
  for (const auto & sample : samples) {
    EXPECT_LE(
      sample.control.velocity.norm(), parameters.second_order.max_velocity_xy + 1.0e-9);
    EXPECT_LE(
      sample.control.acceleration.norm(),
      parameters.second_order.max_acceleration_xy + 1.0e-9);
  }
  EXPECT_TRUE(samples.back().control.position.isApprox(Eigen::Vector3d(3.0, 0.0, 0.0)));
}

TEST(ReferenceGenerator, SearchStopPreservesPositionAndVelocityAtEveryProfilePhase)
{
  ReferenceGeneratorParameters p;
  p.trapezoidal.max_velocity_xy = p.s_curve.max_velocity_xy = p.second_order.max_velocity_xy = .15;
  p.s_curve.max_jerk_xy = .4;
  p.s_curve.max_deceleration_xy = p.s_curve.max_acceleration_xy = .12;
  for (auto type : {ReferenceGeneratorType::kTrapezoidalProfile,
      ReferenceGeneratorType::kSecondOrderFilter, ReferenceGeneratorType::kJerkLimitedSCurve})
  {
    auto g = make_reference_generator(type, p);
    for (int tick = 0; tick < 650; tick += 7) {
      g->reset({0., 0., .9}, 2.1, {0., -.54, .9}, 2.1);
      for (int i = 0; i < tick; ++i) {g->update(.01);}
      auto prev = g->sample();
      g->request_stop();
      const auto same = g->sample().control;
      ASSERT_LT((same.position - prev.control.position).norm(), 1.e-9);
      ASSERT_LT((same.velocity - prev.control.velocity).norm(), 1.e-9);
      for (int i = 0; i < 500 && !prev.finished; ++i) {
        const auto next = g->update(.01);
        ASSERT_NEAR(next.control.position.z(), .9, 1.e-12);
        ASSERT_NEAR(next.control.yaw, 2.1, 1.e-12);
        ASSERT_LE(next.control.position.y(), prev.control.position.y() + 1.e-10);
        ASSERT_GE(next.control.position.y(), -.54 - 1.e-10);
        ASSERT_LE(next.control.velocity.norm(), .15 + 1.e-9);
        ASSERT_LE((next.control.position - prev.control.position).norm(), .0015 + 1.e-9);
        if (type == ReferenceGeneratorType::kJerkLimitedSCurve) {
          ASSERT_LE((next.control.acceleration - prev.control.acceleration).norm(), .004 + 1.e-9);
        }
        prev = next;
      }
      ASSERT_TRUE(prev.finished);
      ASSERT_TRUE(prev.control.velocity.isZero());
    }
  }
}

TEST(TagSearch, FilterFeedForwardTracksLimitedVelocityAcrossBothSides)
{
  ReferenceGeneratorParameters p;
  auto & f = p.second_order;
  f.wn_xy = 1.2;
  f.zeta_xy = 1.;
  f.max_velocity_xy = .15;
  f.max_acceleration_xy = .12;
  f.completion_position_tolerance = .0005;
  f.completion_velocity_tolerance = .001;
  f.use_limited_acceleration = true;
  auto g = make_reference_generator(ReferenceGeneratorType::kSecondOrderFilter, p);
  double start = 0.;
  double elapsed = 1.2;  // 入点等待。
  // 03 号机最远先搜 1 m，再跨过原点搜索另一侧，换向不重置总计时。
  constexpr double timeout = 42.;
  for (double end : {1., -1.}) {
    g->reset({start, 0., .9}, 0., {end, 0., .9}, 0.);
    auto prev = g->sample();
    while (!prev.finished && elapsed < timeout) {
      const auto next = g->update(.01);
      if (!next.finished) {
        EXPECT_NEAR(next.control.acceleration.x(),
          (next.control.velocity.x() - prev.control.velocity.x()) / .01, 1.e-9);
      }
      ASSERT_LE((next.control.position - prev.control.position).norm(), .0015 + 1.e-9);
      elapsed += .01;
      prev = next;
    }
    ASSERT_TRUE(prev.finished);
    elapsed += .3 + 1.2;  // 保持与新帧复核。
    start = end;
  }
  EXPECT_LT(elapsed, timeout);
}

TEST(TagSearch, LastPointCanReturnOneMetreWithoutForwardClearance)
{
  tag::Parameters c{};
  c.limit = 1.12;
  c.margin = .12;
  tag::Sweep last;
  last.bounds({0., 0., .75}, {6.06, 0., .75}, std::nullopt, c);
  EXPECT_DOUBLE_EQ(last.forward, 0.);
  const auto stop = last.next_stop(c, 0., false);
  ASSERT_TRUE(stop);
  EXPECT_DOUBLE_EQ(*stop, -1.);
  EXPECT_DOUBLE_EQ(6.06 + *stop, 5.06);
  EXPECT_FALSE(last.next_stop(c, *stop, false));
}

TEST(TagSearch, SweepUsesOneFixedAxisAndOnlyClearedSides)
{
  tag::Parameters c{};
  c.limit = .6;
  c.margin = .06;
  tag::Sweep turn;
  turn.bounds({0., 0., 1.}, {0., -.4, 1.}, Eigen::Vector3d(1., -.4, 1.), c);
  EXPECT_EQ(turn.axis, -Eigen::Vector2d::UnitY());
  EXPECT_NEAR(*turn.next_stop(c, 0., false), -.34, 1.e-9);
  EXPECT_FALSE(turn.next_stop(c, -.34, false));
  tag::Sweep straight;
  straight.bounds({1., 0., 1.}, {0., 0., 1.}, Eigen::Vector3d(-.3, 0., 1.), c);
  EXPECT_NEAR(*straight.next_stop(c, 0., true), -.54, 1.e-9);
  // 停车后丢码，只继续当前侧剩余的范围。
  EXPECT_NEAR(*straight.next_stop(c, -.12, true), -.54, 1.e-9);
  EXPECT_NEAR(*straight.next_stop(c, -.54, true), .24, 1.e-9);
  EXPECT_FALSE(straight.next_stop(c, .24, true));
  tag::Sweep zero;
  c.clearance = .6;
  zero.bounds({0., 0., 1.}, {0., 0., 1.}, Eigen::Vector3d::UnitX(), c);
  EXPECT_FALSE(zero.next_stop(c, 0., false));
}

TEST(TagSearch, RawEvidenceUsesArrivalAgeWithoutRequiringLineGeometry)
{
  tag::Evidence evidence;
  line::Input input;
  input.basis.known = input.raw_valid = true;
  input.raw_ns = 1'000'000'000;
  input.now_ns = input.raw_arrival_ns = 100'000'000'000;
  input.goal.x() = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(evidence.append(input));
  // 设备时间戳未变化时，重复回调不能刷新首个样本的到达时间。
  input.now_ns += 500'000'000;
  input.raw_arrival_ns = input.now_ns;
  EXPECT_TRUE(evidence.append(input));
  ++input.now_ns;
  EXPECT_FALSE(evidence.append(input));
  EXPECT_EQ(evidence.raw.size(), 1U);
}

TEST(TagSearch, MatchByAcquisitionIncludingDeviceUptimeAndRejectOldOrRepeatedFrames)
{
  tag::Evidence e;
  line::Input in;
  in.basis.known = in.raw_valid = true;
  in.now_ns = in.raw_arrival_ns = 100'000'000'000;
  in.raw_ns = 500'000'000;
  e.begin(in.now_ns - 1);
  ASSERT_TRUE(e.append(in));
  const auto first = in.now_ns;
  in.raw_ns += 100'000'000;
  in.now_ns += 100'000'000;
  in.raw_arrival_ns = in.now_ns;
  in.raw.x() = .03;
  ASSERT_TRUE(e.append(in));
  e.observe(first, in.now_ns, true, true);
  e.observe(first, in.now_ns, true, true);
  ASSERT_TRUE(e.last_seen_pose);
  EXPECT_EQ(e.last_seen_pose->position.x(), 0.);
  EXPECT_FALSE(e.seen_enroute);
  e.observe(in.now_ns, in.now_ns, true, true);
  EXPECT_EQ(e.last_seen_pose->position.x(), .03);
  EXPECT_TRUE(e.seen_enroute);
  e.begin(in.now_ns);
  e.observe(first, in.now_ns, true, false);
  e.observe(in.now_ns + 1, in.now_ns + 300'000'000, true, false);
  EXPECT_EQ(e.frames, 0);
  EXPECT_EQ(e.hits, 0);
  in.raw_ns = 42;
  EXPECT_FALSE(e.append(in));
}

}  // namespace onboard_control
