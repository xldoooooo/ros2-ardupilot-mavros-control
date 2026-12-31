/** @file test_motion_guard.cpp
 * @brief Exercise the shared leg guard and post-DOB limits with deterministic measurements.
 */
#include <gtest/gtest.h>

#include <algorithm>

#include "onboard_control/waypoint_segment.hpp"

namespace onboard_control
{
namespace
{
using Mode = MotionGuardMode;
using State = MotionGuardState;
using Method = ReferenceGeneratorType;
constexpr double kDt = .01;  // Nominal 100 Hz control period.
const Eigen::Vector3d kAxis(.6, -.8, 0.), kLeft(.8, .6, 0.);

WaypointSegment begin(Method method, Mode mode)
{
  WaypointSegment leg;
  leg.select(method);
  leg.prepare({}, mode);
  leg.anchor({10. * kAxis, 0.});
  leg.started(1, leg.initial_sample(Eigen::Vector3d::Zero(), 0.));
  return leg;
}

/** The same nominal flight drives every exercised method before injecting a bad measurement. */
GuidanceInput cruise(WaypointSegment & leg)
{
  GuidanceInput input{kDt};
  input.position_error = .03;
  input.stationary_seconds = 0.;
  for (int i = 0; i < 400; ++i) {
    const auto reference = leg.advance(input).control;
    input.measured.velocity = reference.velocity;
    input.measured.position += kDt * reference.velocity;
  }
  return input;
}
}  // namespace

TEST(MotionGuard, MonitorRecordsFaultWithoutChangingAnyCommandOrCompletion)
{
  for (const auto method : {Method::kStepPosition, Method::kSecondOrderFilter,
    Method::kTrapezoidalProfile, Method::kJerkLimitedSCurve, Method::kPathFollow})
  {
    auto off = begin(method, Mode::kOff);
    auto monitor = begin(method, Mode::kMonitor);
    auto input = cruise(off);
    cruise(monitor);
    DobController a({}), b({});
    for (int tick = 0; tick < 300; ++tick) {
      input.stationary_seconds = .5;
      input.position_error = .8;
      input.measured.velocity = -.7 * kAxis;
      const auto disabled = off.advance(input), observed = monitor.advance(input);
      EXPECT_EQ(off.guard().state(), State::kIdle);
      EXPECT_EQ(monitor.guard().state(), State::kBraking);
      ASSERT_EQ(disabled.finished, observed.finished);
      ASSERT_EQ(disabled.control.position, observed.control.position);
      ASSERT_EQ(disabled.control.velocity, observed.control.velocity);
      ASSERT_EQ(disabled.control.acceleration, observed.control.acceleration);
      const auto left = a.compute(input.measured, disabled.control, kDt, true);
      const auto right = b.compute(input.measured, observed.control, kDt, true);
      ASSERT_TRUE(left.valid && right.valid);
      ASSERT_EQ(left.mapped_acceleration, right.mapped_acceleration);
      ASSERT_EQ(left.thrust, right.thrust);
    }
  }
}

TEST(MotionGuard, EnforcedPositionStepCannotPulseAtTheFullControllerLimit)
{
  const auto limits = ReferenceGeneratorParameters{}.s_curve;
  for (auto mode : {Mode::kOff, Mode::kMonitor, Mode::kEnforce}) {
    auto leg = begin(Method::kStepPosition, mode);
    DobController controller({});
    GuidanceInput input{kDt};
    double last = limits.max_acceleration_xy;
    for (const double fraction : {0., .75, 1., 1.2, 1., .75, 1.}) {
      input.measured.velocity = fraction * limits.max_velocity_xy * kAxis;
      input.measured.position += kDt * input.measured.velocity;
      const auto sample = leg.advance(input);
      ASSERT_EQ(sample.control.position, 10. * kAxis);
      ASSERT_FALSE(sample.control.along_track.braking);
      const auto out = controller.compute(input.measured, sample.control, kDt, false);
      ASSERT_TRUE(out.valid);
      const double forward = kAxis.dot(out.mapped_acceleration);
      if (mode == Mode::kEnforce) {
        ASSERT_LE(forward, limits.max_acceleration_xy + 1.e-9);
        if (fraction >= 1.) {EXPECT_LE(forward, 1.e-9);}
        else {
          EXPECT_GT(forward, 0.);
          EXPECT_LE(forward, last + 1.e-9);
          last = forward;
        }
      } else {
        EXPECT_GT(forward, limits.max_acceleration_xy);
      }
    }
  }
}

TEST(MotionGuard, PositionStepChecksOnlyTravelAttainableDuringAcceleration)
{
  ReferenceGeneratorParameters limits;
  limits.s_curve.max_velocity_xy = 1.;
  limits.s_curve.max_acceleration_xy = .35;
  for (const bool frozen : {false, true}) {
    MotionGuard guard;
    ControlReference ref;
    ref.position = 13. * kAxis;
    guard.begin(Mode::kEnforce, Method::kStepPosition, Eigen::Vector3d::Zero(), ref.position, limits);
    GuidanceInput input{kDt};
    for (int i = 0; i <= 60; ++i) {
      // Healthy step response in SITL travels about 1.7 cm in the first half-second.
      const double t = frozen ? 0. : std::max(0., i * kDt - .2);
      input.measured.velocity = .35 * t * kAxis;
      input.measured.position = .5 * .35 * t * t * kAxis;
      const auto decision = guard.update(input, ref);
      ASSERT_EQ(decision.brake, frozen && i >= 50);
    }
  }
}

TEST(MotionGuard, BrakeOutranksObserverAndSlewUntilBothSourcesHaveRecovered)
{
  for (auto method : {Method::kTrapezoidalProfile, Method::kJerkLimitedSCurve, Method::kPathFollow}) {
    auto leg = begin(method, Mode::kEnforce);
    auto input = cruise(leg);
    ControllerParameters gains;
    gains.max_jerk_xy = 1.;
    DobController controller(gains);
    input.measured.velocity = -3.6 * kAxis;
    input.measured.position += .3 * kLeft;
    for (int tick = 0; tick < 500; ++tick) {
      input.stationary_seconds = tick < 100 ? .5 : 0.;
      input.position_error = tick < 300 ? 1. : .02;
      if (tick >= 300 && tick < 380) {input.position_error.reset();}
      if (tick >= 380 && tick <= 460) {input.stationary_seconds.reset();}
      const auto frozen = leg.advance(input);
      ASSERT_FALSE(frozen.finished);
      ASSERT_TRUE(frozen.control.along_track.braking);
      const auto out = controller.compute(input.measured, frozen.control, kDt, true, true);
      ASSERT_TRUE(out.valid);
      EXPECT_LE(kAxis.dot(out.mapped_acceleration), 1.e-9);
      if (tick > 300) {EXPECT_NEAR(kAxis.dot(out.mapped_acceleration), 0., 1.e-9);}
    }
    EXPECT_EQ(leg.guard().state(), State::kRecovering);
    input.measured.velocity.setZero();
    input.position_error = .5;  // A second conflict invalidates the recovery window.
    leg.advance(input);
    input.position_error = 0.;
    input.measured.position = 4. * kAxis;
    for (int i = 0; i < 49; ++i) {ASSERT_TRUE(leg.advance(input).control.along_track.braking);}
    const auto resumed = leg.advance(input);
    EXPECT_EQ(leg.guard().state(), State::kNormal);
    EXPECT_FALSE(resumed.control.along_track.braking);
    EXPECT_LT((resumed.control.position - input.measured.position).norm(), .001);
    EXPECT_LT(resumed.control.velocity.norm(), .01);
  }
}

TEST(MotionGuard, ShortDisagreementAndVerifiedHeadwindDoNotLatchStop)
{
  for (auto method : {Method::kTrapezoidalProfile, Method::kPathFollow}) {
    auto leg = begin(method, Mode::kEnforce);
    auto input = cruise(leg);
    input.measured.velocity = -.1 * kAxis;
    for (int tick = 0; tick < 600; ++tick) {
      input.measured.position += input.measured.velocity * kDt;
      input.position_error = tick < 8 ? .45 : .03;
      const auto sample = leg.advance(input);
      ASSERT_FALSE(sample.control.along_track.braking);
      ASSERT_LE(kAxis.dot(sample.control.position - input.measured.position), .800001);
      if (tick < 8) {ASSERT_EQ(leg.guard().state(), State::kNormal);}
    }
    for (int tick = 0; tick < 400; ++tick) {
      input.measured.velocity = .3 * kAxis;
      input.measured.position += input.measured.velocity * kDt;
      ASSERT_FALSE(leg.advance(input).control.along_track.braking);
    }
    EXPECT_EQ(leg.guard().state(), State::kNormal);
    leg.next_point();
    EXPECT_EQ(leg.guard().state(), State::kIdle);
  }
}

TEST(MotionGuard, TimedResumeCancelsReverseDriftBeforeStartingTheRemainingLeg)
{
  // The FCU and external estimates agree again but the vehicle is still moving backwards.
  auto leg = begin(Method::kTrapezoidalProfile, Mode::kEnforce);
  auto input = cruise(leg);
  DobController controller({});
  input.stationary_seconds = .6;
  for (int i = 0; i < 200; ++i) {leg.advance(input);}
  ASSERT_EQ(leg.guard().state(), State::kBraking);
  input.stationary_seconds = 0.;
  input.measured.velocity = -.6 * kAxis;
  input.external_velocity = input.measured.velocity.head<2>();
  for (int i = 0; i < 49; ++i) {
    input.measured.position += kDt * input.measured.velocity;
    ASSERT_TRUE(leg.advance(input).control.along_track.braking);
  }
  const auto limit = ReferenceGeneratorParameters{}.trapezoidal.max_acceleration_xy;
  for (int i = 0; i < 110; ++i) {
    input.measured.position += kDt * input.measured.velocity;
    const auto sample = leg.advance(input);
    const auto out = controller.compute(input.measured, sample.control, kDt, true);
    ASSERT_TRUE(out.valid);
    ASSERT_LE(kAxis.dot(out.mapped_acceleration), limit + 1.e-9);
    ASSERT_FALSE(sample.finished || sample.control.along_track.braking);
    ASSERT_NEAR(kAxis.dot(sample.control.velocity), 0., 1.e-9);
    ASSERT_NEAR(kAxis.dot(sample.control.position - input.measured.position), 0., 1.e-9);
  }
  input.measured.velocity.setZero();
  input.external_velocity->setZero();
  const auto resumed = leg.advance(input);
  EXPECT_LT((resumed.control.position - input.measured.position).norm(), .001);
  EXPECT_LT(resumed.control.velocity.norm(), .01);
  EXPECT_GT(kAxis.dot(resumed.control.velocity), 0.);
  EXPECT_EQ(leg.guard().state(), State::kNormal);
}

TEST(MotionGuard, PassingTheGoalWhileCancellingDriftDoesNotDemandForwardProgress)
{
  // After crossing the endpoint the remaining leg points back. The FCU may still
  // report the original direction while external velocity has just changed sign.
  auto leg = begin(Method::kTrapezoidalProfile, Mode::kEnforce);
  auto input = cruise(leg);
  input.stationary_seconds = .6;
  for (int i = 0; i < 180; ++i) {leg.advance(input);}
  input.stationary_seconds = 0.;
  input.measured.position = 10.1 * kAxis;
  input.measured.velocity = .32 * kAxis;
  input.external_velocity = .15 * kAxis.head<2>();
  for (int i = 0; i < 50; ++i) {
    input.measured.position += kDt * input.measured.velocity;
    leg.advance(input);
  }
  ASSERT_EQ(leg.guard().state(), State::kNormal);
  input.external_velocity = -.05 * kAxis.head<2>();
  for (int i = 0; i < 80; ++i) {
    input.measured.position += kDt * input.measured.velocity;
    const auto sample = leg.advance(input);
    ASSERT_FALSE(sample.control.along_track.braking);
    ASSERT_TRUE(sample.control.along_track.active());
    ASSERT_DOUBLE_EQ(sample.control.along_track.forward_limit, 0.);
    ASSERT_FALSE(sample.finished);
  }
  input.stationary_seconds = .6;
  ASSERT_TRUE(leg.advance(input).control.along_track.braking);
}

TEST(MotionGuard, ASecondFreezeDuringReverseDriftCannotKeepApplyingThrust)
{
  auto leg = begin(Method::kJerkLimitedSCurve, Mode::kEnforce);
  auto input = cruise(leg);
  input.stationary_seconds = .6;
  for (int i = 0; i < 220; ++i) {leg.advance(input);}
  input.stationary_seconds = 0.;
  input.measured.velocity = -.3 * kAxis;
  for (int i = 0; i < 50; ++i) {leg.advance(input);}
  ASSERT_EQ(leg.guard().state(), State::kNormal);
  DobController controller({});
  for (int i = 1; i <= 120; ++i) {
    input.stationary_seconds = i * kDt;
    const auto sample = leg.advance(input);
    const auto out = controller.compute(input.measured, sample.control, kDt, true);
    ASSERT_TRUE(out.valid);
    if (i >= 10) {ASSERT_LE(kAxis.dot(out.mapped_acceleration), 1.e-9);}
    if (i >= 50) {
      ASSERT_TRUE(sample.control.along_track.braking);
      ASSERT_NEAR(kAxis.dot(out.mapped_acceleration), 0., 1.e-9);
    }
  }
}

TEST(MotionGuard, SlowStartOnShortLegUsesTravelOverTheSameInterval)
{
  // A rising velocity applied retroactively over half a second overstates the distance.
  MotionGuard guard;
  guard.begin(Mode::kEnforce, Method::kPathFollow, Eigen::Vector3d::Zero(), .049 * kAxis, {});
  GuidanceInput input{kDt};
  input.position_error = .004;
  input.stationary_seconds = 0.;
  ControlReference reference;
  for (int tick = 1; tick <= 70; ++tick) {
    const double t = tick * kDt;
    reference.velocity = .2 * t * t * kAxis;
    input.measured.velocity = .2 * reference.velocity;
    input.measured.position += kDt * input.measured.velocity;
    ASSERT_FALSE(guard.update(input, reference).brake);
  }
}

TEST(MotionGuard, ConfirmedReverseMotionSurvivesSpeedLagAfterRecovery)
{
  // Both sources see retreat. Raw displacement confirms its speed even while the
  // FCU estimate lags the turn-around by more than the recovery tolerance.
  auto leg = begin(Method::kPathFollow, Mode::kMonitor);
  auto input = cruise(leg);
  input.position_error = .2;
  input.external_velocity = -.25 * kAxis.head<2>();
  input.measured.velocity = -.54 * kAxis;
  input.velocity_consistent = true;
  for (int i = 0; i < 75; ++i) {
    input.measured.position += kDt * input.measured.velocity;
    ASSERT_FALSE(leg.advance(input).control.along_track.braking);
  }
  input.velocity_consistent = false;
  for (int i = 0; i < 65; ++i) {leg.advance(input);}
  EXPECT_EQ(leg.guard().state(), State::kBraking);
}

TEST(MotionGuard, ABriefFreezeDoesNotBrakeAndABackwardsEstimateCannotIncreaseThrust)
{
  for (auto method : {Method::kTrapezoidalProfile, Method::kPathFollow}) {
    auto leg = begin(method, Mode::kEnforce);
    auto input = cruise(leg);
    DobController controller({});
    for (int tick = 0; tick <= 60; ++tick) {
      input.stationary_seconds = tick * kDt;
      input.measured.velocity = -3.6 * kAxis;
      const auto sample = leg.advance(input);
      const auto output = controller.compute(input.measured, sample.control, kDt, true, true);
      ASSERT_TRUE(output.valid);
      if (tick < 9) {ASSERT_EQ(leg.guard().state(), State::kNormal);}
      if (tick >= 10) {ASSERT_LE(kAxis.dot(output.mapped_acceleration), 1.e-9);}
      if (tick < 45) {ASSERT_FALSE(sample.control.along_track.braking);}
      if (tick >= 50) {ASSERT_TRUE(sample.control.along_track.braking);}
    }
  }
}

TEST(MotionGuard, ThePositionTurningPointMayFollowACorroboratedVelocityReversal)
{
  MotionGuard guard;
  guard.begin(Mode::kEnforce, Method::kPathFollow, Eigen::Vector3d::Zero(), 10. * kAxis, {});
  GuidanceInput input{kDt};
  input.position_error = .006;
  input.stationary_seconds = 0.;
  input.velocity_consistent = true;
  input.measured.position = 10.05 * kAxis;
  ControlReference reference;
  reference.velocity = -.05 * kAxis;
  guard.update(input, reference);
  // During the final correction, velocity changes sign before the position turns.
  // There is little net travel over 0.5 s, but both parts of the turn are real.
  for (int i = 0; i < 50; ++i) {
    input.measured.position += (i < 20 ? .00025 : -.0002) * kAxis;
    input.measured.velocity = (i < 6 ? .01 : -.02) * kAxis;
    input.external_velocity = input.measured.velocity.head<2>();
    ASSERT_FALSE(guard.update(input, reference).brake);
  }
  // At the same distance from the endpoint a real freeze must still be detected.
  input.measured.velocity.setZero();
  input.external_velocity->setZero();
  for (int i = 1; i <= 55; ++i) {
    input.stationary_seconds = i * kDt;
    guard.update(input, reference);
  }
  ASSERT_EQ(guard.state(), State::kBraking);
}

TEST(MotionGuard, FinalApproachCanResumeWithinTheSameHalfSecondAsARetreat)
{
  for (const double sign : {-1., 1.}) {
    MotionGuard guard;
    guard.begin(Mode::kEnforce, Method::kPathFollow, Eigen::Vector3d::Zero(), 10. * kAxis, {});
    GuidanceInput input{kDt};
    input.position_error = .02;
    input.stationary_seconds = 0.;
    input.velocity_consistent = true;
    input.measured.position = (10. - sign * .031) * kAxis;
    ControlReference reference;
    reference.velocity = sign * .018 * kAxis;
    guard.update(input, reference);
    // Reproduce the last turn in SITL. The FCU velocity has already changed sign.
    // 2.4 mm out then 1.2 mm back is real travel toward the target (0.9 mm required).
    for (int tick = 0; tick < 50; ++tick) {
      // The raw displacement check is periodic. Its last result can expire mid-turn.
      input.velocity_consistent = tick < 31 || tick >= 36;
      const double speed = sign * (tick < 36 ? -.0024 / .36 : .0012 / .14);
      input.measured.position += kDt * speed * kAxis;
      input.measured.velocity = sign * (tick < 36 ? .002 : .024) * kAxis;
      input.external_velocity = speed * kAxis.head<2>();
      ASSERT_FALSE(guard.update(input, reference).brake);
    }
    // An unchanged position with plausible forward velocities is still a stall.
    for (int tick = 0; tick < 55; ++tick) {guard.update(input, reference);}
    EXPECT_EQ(guard.state(), State::kBraking);
  }
}

TEST(MotionGuard, SmallVelocityBiasNeedsIndependentEvidenceOfActualRetreat)
{
  for (const bool supported : {false, true}) {
    MotionGuard guard;
    guard.begin(Mode::kEnforce, Method::kPathFollow, Eigen::Vector3d::Zero(), 10. * kAxis, {});
    GuidanceInput input{kDt};
    input.position_error = .02;
    input.stationary_seconds = 0.;
    input.velocity_consistent = true;
    input.measured.position = 10.052 * kAxis;
    ControlReference reference;
    reference.velocity = -.05 * kAxis;
    guard.update(input, reference);
    // Near zero the FCU velocity points toward the goal even while the FCU
    // position and external speed show travel away. The actual turn comes later.
    for (int tick = 0; tick < 50; ++tick) {
      input.measured.position += (tick < 30 ? .0002 : -.00006) * kAxis;
      input.measured.velocity = (tick < 30 ? -.004 : -.03) * kAxis;
      const double outward = supported ? .018 : .0001;
      input.external_velocity = (tick < 20 ? outward : -.01) * kAxis.head<2>();
      guard.update(input, reference);
    }
    EXPECT_EQ(guard.state(), supported ? State::kNormal : State::kBraking);
  }
}

TEST(MotionGuard, OneSchedulingGapDoesNotCertifyAConflictOrARecovery)
{
  MotionGuard guard;
  guard.begin(Mode::kEnforce, Method::kTrapezoidalProfile, Eigen::Vector3d::Zero(), kAxis, {});
  GuidanceInput input{.8};
  ControlReference reference;
  input.position_error = .7;
  EXPECT_FALSE(guard.update(input, reference).brake);
  input.dt = kDt;
  for (int i = 0; i < 50; ++i) {guard.update(input, reference);}
  ASSERT_EQ(guard.state(), State::kBraking);
  input.dt = .8;
  input.position_error = .01;
  EXPECT_TRUE(guard.update(input, reference).brake);
  EXPECT_EQ(guard.state(), State::kRecovering);
}

TEST(MotionGuard, BriefAgreementDuringAnEstimatorCorrectionCannotReleaseTheBrake)
{
  for (auto method : {Method::kTrapezoidalProfile, Method::kPathFollow}) {
    auto leg = begin(method, Mode::kEnforce);
    auto input = cruise(leg);
    input.stationary_seconds = .6;
    ASSERT_TRUE(leg.advance(input).control.along_track.braking);
    input.stationary_seconds = 0.;
    input.position_error = .1;
    input.measured.velocity = .14 * kAxis;
    input.external_velocity = input.measured.velocity.head<2>();
    // Both instantaneous speed estimates agree, but the position correction
    // moves 28 cm in a window in which the vehicle could only travel 7 cm.
    for (int i = 0; i < 60; ++i) {
      input.measured.position += .56 * kDt * kAxis;
      ASSERT_TRUE(leg.advance(input).control.along_track.braking);
    }
    for (int i = 0; i < 55; ++i) {
      input.measured.position += kDt * input.measured.velocity;
      leg.advance(input);
    }
    EXPECT_EQ(leg.guard().state(), State::kNormal);
  }
}

TEST(MotionGuard, ANewSpeedSourceNeedsItsOwnRecoveryWindow)
{
  auto leg = begin(Method::kPathFollow, Mode::kEnforce);
  auto input = cruise(leg);
  input.stationary_seconds = .6;
  ASSERT_TRUE(leg.advance(input).control.along_track.braking);
  input.stationary_seconds = 0.;
  input.measured.velocity.setZero();
  for (int i = 0; i < 40; ++i) {
    ASSERT_TRUE(leg.advance(input).control.along_track.braking);
  }
  input.external_velocity = Eigen::Vector2d::Zero();
  for (int i = 0; i < 49; ++i) {
    ASSERT_TRUE(leg.advance(input).control.along_track.braking);
  }
  EXPECT_FALSE(leg.advance(input).control.along_track.braking);
}

TEST(MotionGuard, AuxiliaryAgreementAtRestCannotClearStalledFeedback)
{
  for (auto method : {Method::kTrapezoidalProfile, Method::kPathFollow}) {
    for (const bool raw : {false, true}) {
      auto leg = begin(method, Mode::kEnforce);
      auto input = cruise(leg);
      if (!raw) {input.stationary_seconds.reset();}
      input.measured.velocity.setZero();
      input.external_velocity = Eigen::Vector2d::Zero();
      for (int i = 0; i < 500; ++i) {
        input.measured.position.z() += .001;
        const auto sample = leg.advance(input);
        if (i > 60) {ASSERT_TRUE(sample.control.along_track.braking);}
      }
      input.measured.position += .1 * kAxis;
      input.local_progressing = false;
      for (int i = 0; i < 130; ++i) {ASSERT_TRUE(leg.advance(input).control.along_track.braking);}
      input.local_progressing = true;
      input.evidence_age = .03;
      for (int i = 0; i < 52; ++i) {ASSERT_TRUE(leg.advance(input).control.along_track.braking);}
      EXPECT_FALSE(leg.advance(input).control.along_track.braking);
    }
  }
}

TEST(MotionGuard, AStuckAuxiliaryVelocityCannotSustainBraking)
{
  for (auto method : {Method::kTrapezoidalProfile, Method::kPathFollow}) {
    auto leg = begin(method, Mode::kEnforce);
    auto input = cruise(leg);
    input.external_velocity = kAxis.head<2>();
    input.position_error = 1.;
    input.velocity_consistent = true;
    double impulse = 0.;
    for (int tick = 0; tick < 1500; ++tick) {
      input.stationary_seconds = tick < 200 ? .7 : 0.;
      const auto sample = leg.advance(input);
      ASSERT_TRUE(sample.control.along_track.braking);
      const double brake = *sample.control.along_track.braking;
      ASSERT_LE(brake, 0.);
      impulse -= brake * kDt;
      if (tick > 1000) {ASSERT_NEAR(brake, 0., 1.e-9);}
    }
    EXPECT_GT(impulse, .3);
    EXPECT_LE(impulse, .6 + 1.e-8);
  }
}

TEST(MotionGuard, OnASlopeAFrozenStationCannotDriveTheHeightReference)
{
  for (auto method : {Method::kTrapezoidalProfile, Method::kPathFollow}) {
    WaypointSegment leg;
    leg.select(method);
    leg.prepare({}, Mode::kEnforce);
    leg.anchor({{6., 0., 1.}, 0.});
    leg.started(1, leg.initial_sample(Eigen::Vector3d::Zero(), 0.));
    auto input = cruise(leg);
    const auto previous = leg.advance(input);
    input.stationary_seconds = .6;
    input.position_error = 1.;
    input.measured.position.x() = 5.9;
    for (int i = 0; i < 400; ++i) {
      const auto paused = leg.advance(input);
      ASSERT_TRUE(paused.control.along_track.braking);
      ASSERT_EQ(paused.control.position.z(), previous.control.position.z());
      ASSERT_EQ(paused.control.velocity.z(), 0.);
      ASSERT_EQ(paused.control.acceleration.z(), 0.);
    }
  }
}

TEST(MotionGuard, AMapCorrectionCannotRotateTheBrakingDirection)
{
  auto leg = begin(Method::kPathFollow, Mode::kEnforce);
  auto input = cruise(leg);
  input.stationary_seconds = .6;
  input.position_error = 1.;
  ASSERT_TRUE(leg.advance(input).control.along_track.braking);
  leg.join_target({10. * kAxis + .2 * kLeft, .2}, .25);
  for (int i = 0; i < 70; ++i) {
    const auto sample = leg.advance(input);
    ASSERT_TRUE(sample.control.along_track.braking);
    ASSERT_NEAR(kLeft.head<2>().dot(sample.control.along_track.tangent), 0., 1.e-9);
    ASSERT_DOUBLE_EQ(sample.control.yaw, 0.);
  }
  input.stationary_seconds = input.position_error = 0.;
  GeneratedReference resumed;
  for (int i = 0; i < 80; ++i) {resumed = leg.advance(input);}
  EXPECT_FALSE(resumed.control.along_track.braking);
  EXPECT_GT(kLeft.head<2>().dot(resumed.control.along_track.tangent), .01);
  EXPECT_NEAR(resumed.control.yaw, .2, 1.e-9);
}
}  // namespace onboard_control
