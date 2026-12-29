/**
 * @file test_dob_controller.cpp
 * @brief PD+DOB output, frame/source transitions, selectable jerk bounds and reset behavior.
 */
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "onboard_control/dob_controller.hpp"

namespace onboard_control
{

/** Generate timestamped native takeoff telemetry with a known velocity slope. */
static TakeoffWindow takeoff_window(double thrust, double acceleration = 0.0)
{
  TakeoffWindow window;
  for (int i = 0; i <= 80; ++i) {
    const double t = i * .01;
    if (i % 2 == 0) {
      window.add_thrust(t, thrust);
    }
    window.add_velocity(t, acceleration * t);
  }
  return window;
}

TEST(DobController, TakeoffUsesFilteredThrustAndTimeWeightedInput)
{
  ControllerParameters p;
  p.hover_throttle = .25;
  auto window = takeoff_window(.25);
  // A rising raw throttle step should not appear instantly at the motor output.
  window.add_thrust(.82, .30);
  window.add_velocity(.82, .01);
  const auto estimate = window.estimate(.82, p);
  ASSERT_TRUE(estimate);
  const double tau = 1. / (4. * M_PI);
  const double input = p.gravity * (p.thrust_ratio - 1.) / .75 * .05 * .02 / (2. * tau + .02);
  EXPECT_NEAR(estimate->input_z, input, 1.e-9);
  // Nonuniform intervals must contribute in proportion to their duration.
  window.add_velocity(.835, .02);
  const auto end = window.estimate(.835, p);
  ASSERT_TRUE(end);
  const double integral = input * .01 + (input + end->input_z) * .0075;
  EXPECT_NEAR(end->disturbance_z, (.02 - integral) / (.835 - .63), 1.e-9);
}

TEST(DobController, TakeoffRejectsIncompleteStaleBrokenOrImplausibleData)
{
  ControllerParameters p;
  EXPECT_FALSE(TakeoffWindow{}.estimate(.8, p));
  auto window = takeoff_window(p.hover_throttle);
  EXPECT_FALSE(window.estimate(.87, p));
  window.add_thrust(.9, p.hover_throttle);
  window.add_velocity(.9, 0.);
  EXPECT_FALSE(window.estimate(.9, p));
  window = takeoff_window(p.hover_throttle);
  window.add_thrust(.81, std::nan(""));
  EXPECT_FALSE(window.estimate(.81, p));
  EXPECT_FALSE(takeoff_window(p.hover_throttle, p.max_disturbance + 1.).estimate(.8, p));
  EXPECT_FALSE(takeoff_window(.01).estimate(.8, p));
}

TEST(DobController, TakeoffSeedsOnlyZAndFadesWithoutChangingGains)
{
  ControllerParameters p;
  p.observer_z = 0.;  // Freeze the estimate so the residual can be checked independently.
  DobController controller(p);
  ASSERT_TRUE(controller.set_hover_throttle(.25));
  ASSERT_TRUE(controller.start_takeoff_handover(takeoff_window(.23, .1), .8));
  VehicleKinematics state;
  state.velocity.x() = .1;
  ControlReference ref;
  ref.position.z() = .1;
  const double input = -.02 * p.gravity / .25;
  const double disturbance = .1 - input;
  const double nominal = p.wn_z * p.wn_z * .1 - disturbance;
  for (int i = 0; i <= 20; ++i) {
    const auto output = controller.compute(state, ref, .01);
    ASSERT_TRUE(output.valid);
    EXPECT_NEAR(output.disturbance.z(), disturbance, 1.e-9);
    const double s = i / 20.;
    EXPECT_NEAR(output.acceleration.z(), input + (nominal - input) * s * s * (3. - 2. * s), 1.e-9);
    if (i == 0) {
      const auto cold = DobController(p).compute(state, ref, .01);
      EXPECT_DOUBLE_EQ(output.acceleration.x(), cold.acceleration.x());
    }
  }
}

TEST(DobController, TakeoffRetainsAppliedInputButDropsResidualOnSwitchOrReset)
{
  ControllerParameters p;
  DobController controller(p);
  const auto window = takeoff_window(.36, .1);
  ASSERT_TRUE(controller.start_takeoff_handover(window, .8));
  const VehicleKinematics state;
  const auto first = controller.compute(state, {}, .01);
  EXPECT_NEAR(first.thrust, .36, 1.e-9);
  ASSERT_TRUE(controller.set_gain_profile(p, &state.velocity));
  const auto second = controller.compute(state, {}, .01);
  const double expected = (first.disturbance.z() - .01 * p.observer_z * first.acceleration.z()) /
    (1. + .01 * p.observer_z);
  EXPECT_NEAR(second.disturbance.z(), expected, 1.e-9);
  EXPECT_NEAR(second.acceleration.z(), -expected, 1.e-9);
  ASSERT_TRUE(controller.start_takeoff_handover(window, .8));
  controller.reset();
  EXPECT_DOUBLE_EQ(controller.compute(state, {}, .01).thrust, p.hover_throttle);
}

TEST(DobController, ConflictingHalfWindowsDoNotInjectAnExtraBrakingCommand)
{
  ControllerParameters p;
  TakeoffWindow window;
  // The first half suggests increasing disturbance, the second suggests the opposite.
  for (int i = 0; i <= 80; ++i) {
    const double t = .01 * i;
    window.add_thrust(t, p.hover_throttle);
    window.add_velocity(t, t < .7 ? 2. * (t - .7) : .7 - t);
  }
  const auto estimate = window.estimate(.8, p);
  ASSERT_TRUE(estimate);
  ASSERT_GT(estimate->disturbance_z, 0.);
  DobController controller(p);
  ASSERT_TRUE(controller.start_takeoff_handover(window, .8));
  VehicleKinematics state;
  state.velocity.z() = -.1;
  ControlReference ref;
  ref.velocity = state.velocity;
  const auto output = controller.compute(state, ref, .01);
  EXPECT_NEAR(output.thrust, p.hover_throttle, 1.e-9);
  EXPECT_NEAR(output.disturbance.z(), 0., 1.e-9);

  // Just beyond the matching range the residual must start at zero continuously.
  controller.reset();
  ASSERT_TRUE(controller.start_takeoff_handover(window, .8));
  const double upper = estimate->disturbance_z + estimate->half_spread_z;
  ref.position.z() = (upper + .001) / (p.wn_z * p.wn_z);
  const auto limited = controller.compute(state, ref, .01);
  EXPECT_NEAR(limited.disturbance.z(), upper, 1.e-9);
  EXPECT_NEAR(limited.thrust, p.hover_throttle, 1.e-9);
}

TEST(DobController, HoverProducesLevelFiniteOutput)
{
  DobController controller(ControllerParameters{});
  const auto output = controller.compute(VehicleKinematics{}, ControlReference{}, 0.01);

  ASSERT_TRUE(output.valid);
  EXPECT_NEAR(output.attitude.x(), 0.0, 1.0e-9);
  EXPECT_NEAR(output.attitude.y(), 0.0, 1.0e-9);
  EXPECT_NEAR(output.attitude.z(), 0.0, 1.0e-9);
  EXPECT_NEAR(output.attitude.w(), 1.0, 1.0e-9);
  EXPECT_NEAR(output.thrust, 0.39, 1.0e-9);
}

TEST(DobController, HoverThrottleCanOnlyBeUpdatedWithFiniteNormalizedValue)
{
  DobController controller(ControllerParameters{});
  EXPECT_TRUE(controller.set_hover_throttle(0.42));
  EXPECT_DOUBLE_EQ(controller.hover_throttle(), 0.42);
  EXPECT_FALSE(controller.set_hover_throttle(-0.1));
  EXPECT_FALSE(controller.set_hover_throttle(std::nan("")));
  EXPECT_DOUBLE_EQ(controller.hover_throttle(), 0.42);
}

TEST(DobController, LargeErrorRespectsTiltAndThrustLimits)
{
  ControllerParameters parameters;
  parameters.max_tilt_rad = 20.0 * M_PI / 180.0;
  DobController controller(parameters);
  VehicleKinematics state;
  ControlReference reference;
  reference.position = Eigen::Vector3d(100.0, -100.0, 100.0);

  const auto output = controller.compute(state, reference, 0.01);
  ASSERT_TRUE(output.valid);
  EXPECT_GE(output.thrust, 0.0);
  EXPECT_LE(output.thrust, 1.0);
  const Eigen::Vector3d body_z = output.attitude * Eigen::Vector3d::UnitZ();
  const double tilt = std::acos(std::clamp(body_z.z(), -1.0, 1.0));
  EXPECT_LE(tilt, parameters.max_tilt_rad + 1.0e-9);
}

TEST(DobController, ResetClearsObserverState)
{
  DobController controller(ControllerParameters{});
  VehicleKinematics moving;
  moving.velocity = Eigen::Vector3d(1.0, -1.0, 0.5);
  controller.compute(moving, ControlReference{}, 0.01);
  EXPECT_GT(controller.disturbance().norm(), 0.0);

  controller.reset();
  EXPECT_DOUBLE_EQ(controller.disturbance().norm(), 0.0);
}

TEST(DobController, TrajectoryModeAddsAccelerationFeedforwardOnlyWhenRequested)
{
  DobController controller(ControllerParameters{});
  ControlReference reference;
  reference.acceleration = Eigen::Vector3d(0.5, 0.0, 0.0);

  const auto baseline = controller.compute(VehicleKinematics{}, reference, 0.01, false);
  controller.reset();
  const auto trajectory = controller.compute(VehicleKinematics{}, reference, 0.01, true);

  ASSERT_TRUE(baseline.valid);
  ASSERT_TRUE(trajectory.valid);
  EXPECT_NEAR(baseline.acceleration.x(), 0.0, 1.0e-12);
  EXPECT_NEAR(trajectory.acceleration.x(), 0.5, 1.0e-12);
}

TEST(DobController, GainProfileSwitchPreservesHoverThrottleAndRejectsInvalidValues)
{
  DobController controller(ControllerParameters{});
  ASSERT_TRUE(controller.set_hover_throttle(0.42));
  ControllerParameters low_bandwidth;
  low_bandwidth.wn_xy = 1.2;
  low_bandwidth.zeta_xy = 1.1;
  low_bandwidth.observer_xy = 0.5;
  VehicleKinematics moving;
  moving.velocity = Eigen::Vector3d(0.4, -0.2, 0.3);
  controller.compute(moving, ControlReference{}, 0.01);
  EXPECT_GT(controller.disturbance().norm(), 0.0);
  EXPECT_TRUE(controller.set_gain_profile(low_bandwidth));
  EXPECT_DOUBLE_EQ(controller.disturbance().norm(), 0.0);
  EXPECT_DOUBLE_EQ(controller.hover_throttle(), 0.42);

  low_bandwidth.wn_xy = -1.0;
  EXPECT_FALSE(controller.set_gain_profile(low_bandwidth));
  EXPECT_DOUBLE_EQ(controller.hover_throttle(), 0.42);
}

/** Reject a bad gain or velocity before changing any observer, actuator or slew history. */
TEST(DobController, RejectedGainSwitchDoesNotChangeSubsequentOutputs)
{
  ControllerParameters base;
  base.max_jerk_xy = base.max_jerk_z = 1.0;
  DobController running(base);
  VehicleKinematics state;
  state.velocity = Eigen::Vector3d(.1, -.1, .2);
  ControlReference reference;
  reference.position = Eigen::Vector3d(.7, -.2, 1.);
  for (int i = 0; i < 30; ++i) {
    running.compute(state, reference, .01, true, true);
  }
  ASSERT_GT(running.disturbance().norm(), 0.0);
  const auto reject = [&](const ControllerParameters & profile, const Eigen::Vector3d * velocity) {
      auto expected = running;
      auto actual = running;
      ASSERT_FALSE(actual.set_gain_profile(profile, velocity));
      for (const double dt : {.005, .02, .01}) {
        const auto before = expected.compute(state, reference, dt, true, true);
        const auto after = actual.compute(state, reference, dt, true, true);
        ASSERT_TRUE(before.valid && after.valid);
        EXPECT_EQ(after.disturbance, before.disturbance);
        EXPECT_EQ(after.acceleration, before.acceleration);
        EXPECT_EQ(after.mapped_acceleration, before.mapped_acceleration);
        EXPECT_EQ(after.attitude.coeffs(), before.attitude.coeffs());
        EXPECT_EQ(after.thrust, before.thrust);
      }
    };
  using Gains = ControllerParameters;
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  const auto infinity = std::numeric_limits<double>::infinity();
  for (auto gain : {&Gains::wn_xy, &Gains::wn_z, &Gains::zeta_xy, &Gains::zeta_z,
    &Gains::observer_xy, &Gains::observer_z})
  {
    auto profile = base;
    for (const double value : {-1., infinity, -infinity, nan}) {
      profile.*gain = value;
      reject(profile, nullptr);
      reject(profile, &state.velocity);
    }
    profile.*gain = 0.;
    if (gain == &Gains::observer_xy || gain == &Gains::observer_z) {
      auto allowed = running;
      EXPECT_TRUE(allowed.set_gain_profile(profile, &state.velocity));
    } else {
      reject(profile, &state.velocity);
    }
  }
  const Eigen::Vector3d invalid_velocity(.1, nan, .2);
  reject(base, &invalid_velocity);
}

TEST(DobController, ContinuousGainSwitchPreservesDisturbanceAndPreviousInputWhileMoving)
{
  DobController controller(ControllerParameters{});
  VehicleKinematics moving;
  moving.velocity = Eigen::Vector3d(0.4, -0.2, 0.3);
  ControlReference reference;
  reference.velocity = moving.velocity;
  controller.compute(moving, reference, 0.01);
  controller.compute(moving, reference, 0.01);
  const Eigen::Vector3d disturbance = controller.disturbance();
  ASSERT_GT(disturbance.norm(), 0.0);

  ControllerParameters next;
  next.wn_xy = next.wn_z = 1.2;
  next.zeta_xy = next.zeta_z = 1.1;
  next.observer_xy = 0.2;
  next.observer_z = 0.9;
  // Repeat activation as waypoint preparation and actual execution do.
  for (int activation = 0; activation < 2; ++activation) {
    ASSERT_TRUE(controller.set_gain_profile(next, &moving.velocity));
    EXPECT_LT((controller.disturbance() - disturbance).norm(), 1e-12);
    const auto output = controller.compute(moving, reference, 0.01, true);
    ASSERT_TRUE(output.valid);
    // With zero nominal input, preserving previous_input keeps the next estimate continuous too.
    EXPECT_LT((output.disturbance - disturbance).norm(), 1e-12);
    EXPECT_LT((output.acceleration + disturbance).norm(), 1e-12);
  }
}

/** FCU frame realignment rotates the observer and active slew history without resetting either. */
TEST(DobController, HorizontalFrameRotationPreservesObserverAndSlewHistory)
{
  ControllerParameters parameters;
  parameters.max_jerk_xy = 2.0;
  parameters.max_jerk_z = 1.0;
  DobController baseline(parameters);
  DobController rotated(parameters);
  VehicleKinematics state;
  state.position = Eigen::Vector3d(0.4, -0.2, 0.8);
  state.velocity = Eigen::Vector3d(0.12, -0.08, 0.05);
  ControlReference reference;
  // Small errors keep the per-axis disturbance clamp and hard output limits inactive.
  reference.position = state.position + Eigen::Vector3d(0.15, 0.1, 0.1);
  reference.velocity = state.velocity + Eigen::Vector3d(0.04, 0.06, 0.03);
  reference.acceleration = Eigen::Vector3d(0.08, -0.04, 0.03);
  reference.yaw = 0.3;
  ControlOutput previous;
  for (int cycle = 0; cycle < 12; ++cycle) {
    previous = baseline.compute(state, reference, 0.01, true, true);
    ASSERT_TRUE(previous.valid);
    ASSERT_TRUE(rotated.compute(state, reference, 0.01, true, true).valid);
  }
  ASSERT_GT(previous.acceleration.head<2>().norm(), 0.1);
  ASSERT_GT(previous.acceleration.z(), 0.05);
  ASSERT_GT(previous.disturbance.head<2>().norm(), 0.01);
  ASSERT_GT(std::abs(previous.disturbance.z()), 0.001);

  const double yaw_delta = 0.63;  // A non-cardinal angle exercises both horizontal components.
  const Eigen::Matrix3d rotation =
    Eigen::AngleAxisd(yaw_delta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  rotated.rotate_horizontal_frame(yaw_delta);
  EXPECT_LT((rotated.disturbance() - rotation * previous.disturbance).norm(), 1e-12);
  EXPECT_DOUBLE_EQ(rotated.disturbance().z(), previous.disturbance.z());
  VehicleKinematics rotated_state;
  rotated_state.position = rotation * state.position;
  rotated_state.velocity = rotation * state.velocity;
  ControlReference rotated_reference;
  rotated_reference.position = rotation * reference.position;
  rotated_reference.velocity = rotation * reference.velocity;
  rotated_reference.acceleration = rotation * reference.acceleration;
  rotated_reference.yaw = reference.yaw + yaw_delta;
  for (int cycle = 0; cycle < 4; ++cycle) {
    const auto expected = baseline.compute(state, reference, 0.01, true, true);
    const auto actual = rotated.compute(rotated_state, rotated_reference, 0.01, true, true);
    ASSERT_TRUE(expected.valid);
    ASSERT_TRUE(actual.valid);
    EXPECT_LT((actual.acceleration - rotation * expected.acceleration).norm(), 1e-12);
    EXPECT_LT((actual.disturbance - rotation * expected.disturbance).norm(), 1e-12);
    EXPECT_NEAR(actual.acceleration.z(), expected.acceleration.z(), 1e-12);
    EXPECT_NEAR(actual.disturbance.z(), expected.disturbance.z(), 1e-12);
    EXPECT_NEAR(actual.thrust, expected.thrust, 1e-12);
    EXPECT_LT((actual.attitude.toRotationMatrix() -
      rotation * expected.attitude.toRotationMatrix()).norm(), 1e-12);
  }
}

/** A one-time velocity-source rebase preserves DOB, slew and vertical dynamics. */
TEST(DobController, HorizontalVelocityRebaseAvoidsObserverImpulseAndPreservesZHistory)
{
  ControllerParameters parameters;
  parameters.max_jerk_xy = 2.0;
  parameters.max_jerk_z = 1.0;
  DobController baseline(parameters);
  DobController rebased(parameters);
  VehicleKinematics state;
  state.velocity = Eigen::Vector3d(0.12, -0.08, 0.05);
  ControlReference reference;
  reference.position = Eigen::Vector3d(0.15, 0.1, 0.1);
  reference.velocity = state.velocity + Eigen::Vector3d(0.04, 0.06, 0.03);
  ControlOutput previous;
  for (int cycle = 0; cycle < 12; ++cycle) {
    previous = baseline.compute(state, reference, 0.01, false, true);
    ASSERT_TRUE(previous.valid);
    ASSERT_TRUE(rebased.compute(state, reference, 0.01, false, true).valid);
  }
  ASSERT_GT(previous.acceleration.head<2>().norm(), 0.1);
  ASSERT_GT(previous.acceleration.z(), 0.05);
  ASSERT_GT(previous.disturbance.head<2>().norm(), 0.01);
  ASSERT_GT(std::abs(previous.disturbance.z()), 0.001);

  const Eigen::Vector2d source_jump(0.6, -0.4);
  VehicleKinematics rebased_state = state;
  rebased_state.velocity.head<2>() += source_jump;
  ControlReference rebased_reference = reference;
  rebased_reference.velocity.head<2>() += source_jump;  // Preserve the nominal PD error.
  rebased.rebase_horizontal_velocity(rebased_state.velocity.head<2>());
  EXPECT_LT((rebased.disturbance() - previous.disturbance).norm(), 1e-12);
  EXPECT_DOUBLE_EQ(rebased.disturbance().z(), previous.disturbance.z());
  for (int cycle = 0; cycle < 4; ++cycle) {
    const auto expected = baseline.compute(state, reference, 0.01, false, true);
    const auto actual = rebased.compute(rebased_state, rebased_reference, 0.01, false, true);
    ASSERT_TRUE(expected.valid);
    ASSERT_TRUE(actual.valid);
    EXPECT_LT((actual.acceleration - expected.acceleration).norm(), 1e-12);
    EXPECT_LT((actual.disturbance - expected.disturbance).norm(), 1e-12);
    EXPECT_NEAR(actual.acceleration.z(), expected.acceleration.z(), 1e-12);
    EXPECT_NEAR(actual.disturbance.z(), expected.disturbance.z(), 1e-12);
    EXPECT_NEAR(actual.thrust, expected.thrust, 1e-12);
    // Later velocity changes remain observer input; do not rebase every cycle.
    const Eigen::Vector3d velocity_step(0.01, -0.005, 0.002);
    state.velocity += velocity_step;
    rebased_state.velocity += velocity_step;
  }
}

/** Enabled slew bounds apply to feedforward, PD changes and reversing commands. */
TEST(DobController, SharedOutputSlewBoundsStepsAndReversals)
{
  ControllerParameters parameters;
  parameters.max_jerk_xy = 6.0;
  parameters.max_jerk_z = 3.0;
  parameters.observer_xy = parameters.observer_z = 0.0;
  DobController controller(parameters);
  Eigen::Vector3d previous = Eigen::Vector3d::Zero();
  for (int cycle = 0; cycle < 60; ++cycle) {
    ControlReference reference;
    const bool feedforward = cycle < 30;
    const double direction = cycle < 15 || cycle >= 45 ? 1.0 : -1.0;
    if (feedforward) {reference.acceleration = direction * Eigen::Vector3d(1.0, 1.0, 0.5);}
    else {reference.position = direction * Eigen::Vector3d(0.2, 0.2, 0.1);}
    const auto output = controller.compute(VehicleKinematics{}, reference, 0.01, feedforward, true);
    ASSERT_TRUE(output.valid);
    EXPECT_LE((output.acceleration - previous).head<2>().norm(), 0.06 + 1e-12);
    EXPECT_LE(std::abs(output.acceleration.z() - previous.z()), 0.03 + 1e-12);
    previous = output.acceleration;
  }
}

/** Gain-only activation preserves the ramp; ending control resets it to zero. */
TEST(DobController, SlewHistorySurvivesGainChangesButNotExplicitReset)
{
  ControllerParameters parameters;
  parameters.max_jerk_xy = 6.0;
  parameters.observer_xy = parameters.observer_z = 0.0;
  DobController controller(parameters);
  ControlReference reference;
  reference.acceleration.x() = 1.0;
  ControlOutput previous;
  for (int cycle = 0; cycle < 20; ++cycle) {
    previous = controller.compute(VehicleKinematics{}, reference, 0.01, true, true);
  }
  ASSERT_NEAR(previous.acceleration.x(), 1.0, 1e-12);
  parameters.wn_xy = 1.2;
  ASSERT_TRUE(controller.set_gain_profile(parameters));
  reference.acceleration.x() = -1.0;
  const auto switched = controller.compute(VehicleKinematics{}, reference, 0.01, true, true);
  EXPECT_NEAR(switched.acceleration.x(), 0.94, 1e-12);
  controller.reset();
  const auto restarted = controller.compute(VehicleKinematics{}, reference, 0.01, true, true);
  EXPECT_NEAR(restarted.acceleration.x(), -0.06, 1e-12);
}

/** The hard tilt bound supplies both reported output and the next slew/observer input. */
TEST(DobController, SlewHistoryUsesTiltLimitedIssuedAcceleration)
{
  ControllerParameters parameters;
  parameters.max_jerk_xy = 6.0;
  parameters.max_tilt_rad = 0.001;
  DobController controller(parameters);
  ControlReference reference;
  reference.acceleration.x() = 1.0;
  const auto first = controller.compute(VehicleKinematics{}, reference, 0.01, true, true);
  ASSERT_TRUE(first.valid);
  const double issued = parameters.gravity * std::tan(parameters.max_tilt_rad);
  EXPECT_NEAR(first.acceleration.x(), issued, 1e-12);
  const auto body_z = first.attitude * Eigen::Vector3d::UnitZ();
  EXPECT_NEAR(parameters.gravity * body_z.x() / body_z.z(), issued, 1e-12);
  reference.acceleration.x() = -1.0;
  VehicleKinematics state;
  state.velocity.x() = issued * 0.001;  // Ideal plant applies the issued input for this cycle.
  const auto second = controller.compute(state, reference, 0.001, true, true);
  EXPECT_NEAR(second.acceleration.x(), issued - 0.006, 1e-12);
  EXPECT_LT(second.disturbance.norm(), 1e-12);
}

/** Bypassing slew responds immediately; re-enabling starts from the last issued command. */
TEST(DobController, OutputSlewSelectionPreservesHistoryAcrossBypass)
{
  ControllerParameters parameters;
  parameters.max_jerk_xy = 10.0;
  parameters.max_jerk_z = 8.0;
  parameters.observer_xy = parameters.observer_z = 0.0;
  DobController controller(parameters);
  ControlReference reference;
  reference.acceleration = Eigen::Vector3d(1.0, 0.0, 0.5);
  const auto bypassed = controller.compute(VehicleKinematics{}, reference, 0.01, true, false);
  ASSERT_TRUE(bypassed.valid);
  EXPECT_LT((bypassed.acceleration - reference.acceleration).norm(), 1e-12);

  reference.acceleration = -reference.acceleration;
  const auto enabled = controller.compute(VehicleKinematics{}, reference, 0.01, true, true);
  ASSERT_TRUE(enabled.valid);
  EXPECT_NEAR(enabled.acceleration.x(), 0.9, 1e-12);
  EXPECT_NEAR(enabled.acceleration.z(), 0.42, 1e-12);
  const auto released = controller.compute(VehicleKinematics{}, reference, 0.01, true, false);
  EXPECT_LT((released.acceleration - reference.acceleration).norm(), 1e-12);
}

/** A bypassed tilt-limited command remains the physical input for both DOB and the next ramp. */
TEST(DobController, BypassedOutputKeepsTiltLimitedObserverInput)
{
  ControllerParameters parameters;
  parameters.max_jerk_xy = 10.0;
  parameters.max_tilt_rad = 0.001;
  DobController controller(parameters);
  ControlReference reference;
  reference.acceleration.x() = 1.0;
  const auto first = controller.compute(VehicleKinematics{}, reference, 0.01, true, false);
  ASSERT_TRUE(first.valid);
  const double issued = parameters.gravity * std::tan(parameters.max_tilt_rad);
  EXPECT_NEAR(first.acceleration.x(), issued, 1e-12);

  VehicleKinematics state;
  state.velocity.x() = issued * 0.001;
  reference.acceleration.x() = -1.0;
  const auto next = controller.compute(state, reference, 0.001, true, true);
  EXPECT_NEAR(next.acceleration.x(), issued - 0.01, 1e-12);
  EXPECT_LT(next.disturbance.norm(), 1e-12);
}

}  // namespace onboard_control
