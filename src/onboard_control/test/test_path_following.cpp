/** @file test_path_following.cpp
 * @brief Deterministic spatial projection, speed limiting and handover tests without ROS.
 */
#include <gtest/gtest.h>

#include "onboard_control/reference_state.hpp"
#include "onboard_control/tag_search.hpp"
#include "onboard_control/waypoint_segment.hpp"

namespace onboard_control
{
namespace
{
using Vector = Eigen::Vector3d;
constexpr auto kPath = ReferenceGeneratorType::kPathFollow;
constexpr double kDt = .01;  // Production controller nominal period in seconds.

WaypointSegment begin_path(const Vector & goal, double yaw = 0.)
{
  WaypointSegment segment;
  segment.select(kPath);
  segment.prepare({});
  segment.anchor({goal, yaw});
  segment.started(0, segment.initial_sample(Vector::Zero(), 0.));
  return segment;
}
}  // namespace

TEST(PathFollowing, BrakesAtMeasuredEndpointAndFinishesHeadingForShortVerticalAndSlopedLegs)
{
  const auto limits = ReferenceGeneratorParameters{}.s_curve;
  for (const Vector & goal : {Vector(0., 0., 0.), Vector(.08, 0., 0.), Vector(0., 0., -.75),
    Vector(2., -2., .7), Vector(0., 13., 0.)})
  {
    auto segment = begin_path(goal, 1.);
    GuidanceInput input{kDt};
    GeneratedReference sample;
    for (int tick = 0; tick < 6000 && !sample.finished; ++tick) {
      sample = segment.advance(input);
      const auto & c = sample.control;
      ASSERT_TRUE(c.position.allFinite() && c.velocity.allFinite() && c.acceleration.allFinite());
      ASSERT_LE(c.velocity.head<2>().norm(), limits.max_velocity_xy + 1.e-9);
      ASSERT_LE(std::abs(c.velocity.z()), limits.max_velocity_z + 1.e-9);
      ASSERT_LE(c.acceleration.head<2>().norm(), limits.max_deceleration_xy + 1.e-9);
      ASSERT_LE(std::abs(c.acceleration.z()), limits.max_deceleration_z + 1.e-9);
      ASSERT_LE(std::abs(sample.yaw_rate), 1. + 1.e-9);
      input.measured.velocity = c.velocity;
      input.measured.position += c.velocity * kDt;
    }
    ASSERT_TRUE(sample.finished) << goal.transpose();
    EXPECT_LT((goal - input.measured.position).norm(), .04);
    EXPECT_TRUE(sample.control.position.isApprox(goal));
    EXPECT_FALSE(sample.control.along_track.active());
    EXPECT_DOUBLE_EQ(sample.control.yaw, 1.);
  }
}

TEST(PathFollowing, LagCannotCreateAlongTrackPositionFeedbackEvenAfterLineCorrection)
{
  const Vector tangent(.6, .8, 0.), normal(-.8, .6, 0.);
  auto segment = begin_path(10. * tangent);
  GuidanceInput input{kDt};
  for (int tick = 0; tick < 500; ++tick) {
    const auto c = segment.advance(input).control;
    input.measured.velocity = c.velocity;
    input.measured.position += c.velocity * kDt;
  }
  input.measured.position = -2. * tangent + .1 * normal;
  auto c = segment.advance(input).control;
  EXPECT_NEAR(tangent.dot(c.position - input.measured.position), 0., 1.e-10);
  EXPECT_NEAR(tangent.dot(c.velocity), .30, 1.e-6);
  c.position += tangent;  // A post-projection adjustment must not reinstate a longitudinal P term.
  ControllerParameters gains;
  gains.observer_xy = 0.;
  const auto output = DobController(gains).compute(input.measured, c, kDt, true);
  ASSERT_TRUE(output.valid);
  EXPECT_NEAR(output.acceleration.dot(tangent), 0., 1.e-6);
  EXPECT_LT(output.acceleration.dot(normal), 0.);
}

TEST(PathFollowing, SlowPositionUpdatesDoNotAccumulateCatchUpDemand)
{
  const ReferenceGeneratorParameters limits;
  auto path = begin_path({10., 0., 0.});
  auto timed = make_reference_generator(ReferenceGeneratorType::kTrapezoidalProfile, limits);
  timed->reset(Vector::Zero(), 0., {10., 0., 0.}, 0.);
  GuidanceInput input{kDt};
  input.measured.velocity.x() = limits.s_curve.max_velocity_xy;
  ControllerParameters gains;
  gains.observer_xy = 0.;  // Isolate position lag while the speed reading is correct.
  DobController following(gains), tracking(gains);
  ControlOutput baseline;
  for (int tick = 0; tick < 1200; ++tick) {
    input.measured.position += .5 * kDt * input.measured.velocity;
    const auto ref = path.advance(input).control;
    const auto out = following.compute(input.measured, ref, kDt, true);
    baseline = tracking.compute(input.measured, timed->update(kDt).control, kDt, true);
    ASSERT_TRUE(out.valid && baseline.valid);
    ASSERT_FALSE(ref.along_track.braking);
    ASSERT_DOUBLE_EQ(ref.position.x(), input.measured.position.x());
    if (tick >= 500) {ASSERT_NEAR(out.acceleration.x(), 0., 1.e-8);}
  }
  EXPECT_NEAR(baseline.acceleration.x(), gains.max_acceleration_xy, 1.e-8);
}

TEST(PathFollowing, FrozenFeedbackBlocksForwardThrustAfterObserverAndReleasesOnMotion)
{
  auto segment = begin_path({10., 0., 0.});
  GuidanceInput input{kDt};
  DobController controller({});
  ReferenceState reference;
  for (int tick = 0; tick < 450; ++tick) {
    const auto sample = segment.advance(input);
    ASSERT_FALSE(sample.finished);
    reference.sample(sample);
    const auto output = controller.compute(input.measured, reference.current(), kDt, true, true);
    ASSERT_TRUE(output.valid);
    ASSERT_LE(output.mapped_acceleration.x(), .18 + 1.e-9);
    if (tick > 200) {ASSERT_LE(output.mapped_acceleration.x(), 1.e-9);}
  }
  input.measured.position.x() = .05;
  input.stationary_seconds = .5;
  EXPECT_TRUE(segment.advance(input).control.along_track.braking);
  input.stationary_seconds = 0.;
  for (int tick = 0; tick < 49; ++tick) {
    ASSERT_TRUE(segment.advance(input).control.along_track.braking);
  }
  EXPECT_FALSE(segment.advance(input).control.along_track.braking);
  reference.hold_target();
  EXPECT_FALSE(reference.current().along_track.active());
  EXPECT_EQ(tag::Search::motion_method(kPath), ReferenceGeneratorType::kTrapezoidalProfile);
}

TEST(PathFollowing, ResumedOdinDoesNotReleaseBrakingWhileFcuExtrapolatesBackwards)
{
  auto segment = begin_path({13., 0., 0.});
  GuidanceInput input{kDt};
  for (int tick = 0; tick < 550; ++tick) {
    input.measured.velocity = segment.advance(input).control.velocity;
    input.measured.position += input.measured.velocity * kDt;
  }
  DobController controller({});
  input.measured.velocity.x() = -.3;
  for (int tick = 0; tick < 1000; ++tick) {
    input.stationary_seconds = tick < 300 ? .5 : 0.;
    input.position_error = tick >= 300 ? 1. : 0.;
    input.measured.position.x() -= .003;
    const auto ref = segment.advance(input).control;
    ASSERT_TRUE(ref.along_track.braking);
    auto out = controller.compute(input.measured, ref, kDt, true);
    ASSERT_TRUE(out.valid);
    ASSERT_LE(out.acceleration.x(), 1.e-9);
    if (tick > 500) {ASSERT_NEAR(out.acceleration.x(), 0., 1.e-9);}
  }
  input.position_error = 0.;
  input.measured.position.x() = 18.;
  for (int tick = 0; tick < 49; ++tick) {
    ASSERT_TRUE(segment.advance(input).control.along_track.braking);
  }
  const auto recovery = segment.advance(input);
  ASSERT_FALSE(recovery.finished);
  EXPECT_DOUBLE_EQ(recovery.control.position.x(), 18.);
  EXPECT_LT(recovery.control.velocity.x(), 0.);
  EXPECT_GT(recovery.control.velocity.x(), -.01);
}

TEST(PathFollowing, PostTakeoffAltitudeCorrectionPreservesVerticalBrakingAndTrim)
{
  // The first waypoint can be just below the handover position with a few mm of XY jitter.
  for (const double x : {.005, .5}) {
    auto segment = begin_path({x, .004, -.15});
    GuidanceInput input{kDt};
    input.measured.position.z() = .15;
    input.measured.velocity.z() = .28;
    input.stationary_seconds = .5;
    ControlReference ref;
    for (int i = 0; i < 100; ++i) {ref = segment.advance(input).control;}
    EXPECT_EQ(ref.along_track.active(), x > .03);
    EXPECT_LE(ref.position.z(), 0.);
    DobController path({}), baseline({});
    const auto constrained = path.compute(input.measured, ref, kDt, true);
    ref.along_track = {};
    const auto normal = baseline.compute(input.measured, ref, kDt, true);
    EXPECT_TRUE(constrained.valid);
    EXPECT_LT(constrained.acceleration.z(), -.15);
    EXPECT_DOUBLE_EQ(constrained.acceleration.z(), normal.acceleration.z());
  }
}

TEST(PathFollowing, FrozenSlowApproachAndReverseAreDetectedBeforeHold)
{
  for (const double station : {4.95, 5.05}) {
    auto segment = begin_path({5., 0., 0.});
    GuidanceInput input{kDt};
    input.measured.position.x() = station;
    for (int tick = 0; tick < 400; ++tick) {
      const auto sample = segment.advance(input);
      ASSERT_FALSE(sample.finished);
      if (tick > 200) {
        ASSERT_TRUE(sample.control.along_track.braking);
        EXPECT_NEAR(*sample.control.along_track.braking, 0., 1.e-8);
      }
    }
    input.measured.position.x() = 5.;
    EXPECT_TRUE(segment.advance(input).finished);
  }
}

TEST(PathFollowing, OscillatingFixesDoNotAccumulateProgressAndRollbackCanRecover)
{
  auto segment = begin_path({10., 0., 0.});
  GuidanceInput input{kDt};
  for (int tick = 0; tick < 500; ++tick) {
    input.measured.position += segment.advance(input).control.velocity * kDt;
  }
  const double origin = input.measured.position.x();
  for (int tick = 0; tick < 200; ++tick) {
    input.measured.position.x() = origin + (tick % 20 < 10 ? .004 : -.004);
    const auto sample = segment.advance(input);
    if (tick > 80) {ASSERT_TRUE(sample.control.along_track.braking);}
  }
  input.measured.position.x() = origin - .8;
  EXPECT_TRUE(segment.advance(input).control.along_track.braking);
  input.measured.position.x() += .04;
  EXPECT_FALSE(segment.advance(input).control.along_track.braking);
}

TEST(PathFollowing, JoinedMapCorrectionMovesGoalWithoutAdvancingAlongTrack)
{
  auto segment = begin_path({5., 0., 0.});
  segment.join_target({{6., 0., 0.}, .3}, 1.);
  GuidanceInput input{kDt};
  input.measured.position.x() = 2.;
  for (int tick = 0; tick < 105; ++tick) {
    const auto sample = segment.advance(input);
    EXPECT_DOUBLE_EQ(sample.control.position.x(), 2.);
    EXPECT_FALSE(sample.finished);
  }
  input.measured.position.x() = 6.;
  GeneratedReference result;
  for (int tick = 0; tick < 500 && !result.finished; ++tick) {result = segment.advance(input);}
  EXPECT_TRUE(result.finished);
  EXPECT_DOUBLE_EQ(result.control.position.x(), 6.);
  EXPECT_NEAR(result.control.yaw, .3, 1.e-9);
}
}  // namespace onboard_control
