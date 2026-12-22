// Deterministic, camera-free tests of the production line consumer and its physical invariants.
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>

#include "onboard_control/line_reference.hpp"
#include "onboard_control/reference_generator.hpp"

namespace onboard_control::line
{
namespace
{
constexpr std::int64_t kTick = 10'000'000;  // Match the production 100 Hz control timer.

class LineTest : public ::testing::Test
{
public:
  void SetUp() override
  {
    in.task = 1;
    in.segment = 1;
    in.goal = {8., 0.};
    in.basis.known = in.raw_valid = true;
    in.basis.session = "A";
    in.now_ns = in.raw_ns = 1'000'000'000;
    in.raw = {1., 0., .9};
    line.prepare(in);
  }

  Observation observation(double y = .2, double angle = 0.) const
  {
    Geometry g;
    g.point = {in.raw.x(), y};
    g.observed_at = in.raw.head<2>();
    g.direction = {std::cos(angle), std::sin(angle)};
    g.direction_quality = g.position_quality = .95;
    g.sigma_rad = .01;
    g.span = 1.2;
    g.stamp_ns = in.now_ns;
    return {in.task, in.segment, in.generation, in.basis.revision, in.basis.session, "line", in.now_ns, g};
  }

  Adjustment update(
    const std::optional<Observation> & obs = {}, bool step = false, std::int64_t tick = kTick)
  {
    line.prepare(in);
    ref.position = {step ? in.goal.x() : in.raw.x(), 0., .9};
    ref.velocity = {.4, 0., -.01};
    ref.acceleration = {.04, 0., .03};
    ref.yaw = 1.23;
    auto out = line.apply(in, obs, in.basis.point(in.raw.head<2>()), step, .3, tick * 1.e-9, ref);
    in.now_ns += tick;
    in.raw_ns += tick;
    return out;
  }
  Input in;
  Reference line;
  ControlReference ref;
};

TEST_F(LineTest, NoLineOrInvalidSampleLeavesStraightReferenceUntouched)
{
  auto obs = observation();
  obs.geometry->point.y() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(update(obs).accepted);
  for (int i = 0; i < 300; ++i) {
    const auto out = update();
    ASSERT_TRUE(out.neutral);
    ASSERT_EQ(ref.position, Eigen::Vector3d(1., 0., .9));
    ASSERT_EQ(ref.velocity, Eigen::Vector3d(.4, 0., -.01));
    ASSERT_EQ(ref.acceleration, Eigen::Vector3d(.04, 0., .03));
    ASSERT_DOUBLE_EQ(ref.yaw, 1.23);
  }
}

TEST_F(LineTest, CorrectedWorldNeverAddsTheLocalOriginTwice)
{
  in.basis.origin = {.085, .05, .06};
  auto out = update(observation(.15));
  ASSERT_TRUE(out.accepted);
  EXPECT_NEAR(out.residual, .20, 1.e-10);
  in.basis.corrected = true;
  in.basis.revision = 1;
  in.basis.translation = {.85, -.15};
  for (int i = 0; i < 200; ++i) {
    out = update();
    ASSERT_NEAR(out.residual, 0., 1.e-10);
    ASSERT_DOUBLE_EQ(ref.position.x(), 1.);
  }
  in.basis.translation.y() = -.10;
  ++in.basis.revision;
  for (int i = 0; i < 450; ++i) {
    out = update();
    ASSERT_NEAR(out.residual, .05, 1.e-10);
  }
  EXPECT_NEAR(out.position, .05, 1.e-4);
  EXPECT_DOUBLE_EQ(line.history()->point.y(), .15);
}

TEST_F(LineTest, TranslationYawDirectionAmbiguityAndOppositeLeg)
{
  in.basis.origin = {.11, -.03, .06};
  constexpr double yaw = .12;
  auto out = update(observation(.2, std::acos(-1.) - yaw));
  ASSERT_TRUE(out.accepted);
  EXPECT_NEAR(out.heading, -yaw, 1.e-9);
  in.basis.corrected = true;
  for (double angle : {yaw, -yaw, yaw}) {
    in.basis.yaw = angle;
    in.basis.translation = {.3, -.06};
    ++in.basis.revision;
    out = update();
    EXPECT_NEAR(out.heading, angle - yaw, 1.e-9);
    Vec2 p = in.basis.point({1., .2});
    EXPECT_NEAR(out.residual, p.y() + std::tan(angle - yaw) * (1. - p.x()), 1.e-9);
  }
  in.segment++;
  std::swap(in.start, in.goal);
  EXPECT_NEAR(update().residual, -out.residual, 1.e-9);
  ASSERT_TRUE(line.history());
  in.start = in.goal;
  in.goal = {0., 3.};
  ++in.segment;
  EXPECT_FALSE(update().usable);
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, DeviceUptimeIsSeparateFromAcquisitionTimeAndMustAdvance)
{
  // Device time is independent of the host. Repeating one old source sample cannot keep it alive.
  in.now_ns += 1'000'000'000'000;
  line = Reference{};
  line.prepare(in);
  ASSERT_TRUE(update(observation()).accepted);
  const auto stamp = in.raw_ns;
  for (int i = 0; i < 55; ++i) {in.raw_ns = stamp; update();}
  ASSERT_FALSE(line.history());
  in.basis.known = true;
  ASSERT_FALSE(update().usable);
  ASSERT_TRUE(update(observation()).accepted);
  in.raw.z() -= .5;
  EXPECT_FALSE(update().usable);
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, FullAndPartialCorrectionHaveOnlyOneAbsoluteResidual)
{
  ASSERT_NEAR(update(observation(.20)).residual, .20, 1.e-12);
  in.basis.corrected = true;
  in.basis.translation = {1.5, -.20};
  ++in.basis.revision;
  ASSERT_NEAR(update().residual, 0., 1.e-12);
  in.basis.translation = {-1.5, -.15};
  ++in.basis.revision;
  for (int i = 0; i < 300; ++i) {
    ASSERT_NEAR(update().residual, .05, 1.e-12);
    ASSERT_EQ(ref.position.x(), in.raw.x());
  }
  ASSERT_NEAR(ref.position.y(), .05, .0001);
  std::swap(in.start, in.goal);
  ++in.segment;
  EXPECT_NEAR(update().residual, -.05, 1.e-12);
}

TEST_F(LineTest, ReacquisitionAndRepeatedReversalsLeaveBrakingMargin)
{
  auto last = update();
  for (int i = 1; i < 5000; ++i) {
    const auto out = update(observation(i % 287 < 145 ? .43 : -.43));
    ASSERT_LE(std::abs(out.position), .24);
    ASSERT_LE(std::abs(out.velocity), .15001);
    ASSERT_LE(std::abs(out.acceleration), .12001);
    ASSERT_LE(std::abs(last.acceleration - out.acceleration), .00801);
    last = out;
  }
}

TEST_F(LineTest, SustainedFiveDegreeLineReturnsToOriginalGoalAndRejoinsOnTheSameSide)
{
  const double angle = 5. * std::acos(-1.) / 180.;
  const double slope = std::tan(angle);
  in.goal = {13., 0.};
  line = Reference{};
  for (int leg = 0; leg < 2; ++leg) {
    const double sign = leg ? -1. : 1.;
    Adjustment last;
    double peak = 0.;
    for (int i = 0; i < 2000; ++i) {
      // Trapezoid with a 1 m/s cruise and 0.5 m/s² braking, then a five second hold.
      const double t = i * .01, left = std::max(0., 15. - t);
      const double distance = t < 2. ? .25 * t * t : (left < 2. ? 13. - .25 * left * left : t - 1.);
      const double x = in.start.x() + sign * distance;
      in.raw = {x, sign * last.position, 1.};
      line.prepare(in);
      // The stripe disappears as the original turn point leaves the camera footprint.
      std::optional<Observation> obs;
      if (x < 10.5 && i % 10 == 0) {
        obs = observation(x * slope, angle);
        if (leg || x > 1.2) {
          obs->geometry->anchor = Anchor{obs->geometry->point, obs->geometry->direction};
        }
      }
      ref.position = {x, 0., 1.};
      ref.velocity = {sign * std::min({1., .5 * t, .5 * left}), 0., 0.};
      ref.acceleration.setZero();
      const auto a = line.apply(in, obs, in.raw.head<2>(), false, .3, .01, ref);
      ASSERT_LE(std::abs(a.velocity), .15001);
      ASSERT_LE(std::abs(a.acceleration), .12001);
      ASSERT_LE(std::abs(a.acceleration - last.acceleration), .00801);
      ASSERT_NEAR(ref.position.x(), x, 1.e-10);
      ASSERT_GE(ref.position.y(), -.002);
      if (x >= 5. && x <= 7.) {
        ASSERT_NEAR(ref.position.y(), x * slope, .035);
      }
      if (left == 0.) {
        ASSERT_LE(ref.position.y(), .24);
      }
      peak = std::max(peak, ref.position.y());
      last = a;
      in.now_ns += kTick;
      in.raw_ns += kTick;
    }
    // Both legs reach the line at 7 m. The return should brake before it
    // overshoots the incoming line, so its peak can be below the outbound one.
    EXPECT_GT(peak, 7. * slope - .015);
    EXPECT_LT(peak, 9. * slope);
    EXPECT_TRUE(last.neutral);
    EXPECT_EQ(ref.position.head<2>(), in.goal);
    std::swap(in.start, in.goal);
    ++in.segment;
  }
}

TEST_F(LineTest, VerifiedOffsetIsRawAndBoundedAcrossTagRevisionAndReset)
{
  in.goal = {30., 0.};
  in.raw.y() = 1.5;
  line = Reference{};
  line.prepare(in);
  auto obs = observation(1.5);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).accepted);
  for (int i = 0; i < 1500; ++i) {
    ASSERT_LE(std::abs(update().position), 1.32);
  }
  EXPECT_NEAR(ref.position.y(), 1.30, .001);
  in.basis.corrected = true;
  in.basis.translation.y() = -1.5;
  ++in.basis.revision;
  for (int i = 0; i < 1500; ++i) {
    ASSERT_NEAR(update().residual, 0., 1.e-10);
  }
  EXPECT_TRUE(update().neutral);
  in.basis.session = "new";
  EXPECT_TRUE(update().neutral);
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, RebasedHoverApproachIsNotAnotherLineOffset)
{
  in.basis.corrected = true;
  in.basis.translation.y() = -.2;
  in.basis.revision++;
  line.prepare(in);
  for (int i = 0; i < 100; ++i) {
    ref.position = {1., -.20 + i * .001, 1.5};
    const auto before = ref.position;
    const auto out = line.apply(in, observation(), before.head<2>(), false, .3, .01, ref);
    ASSERT_TRUE(out.accepted && out.neutral);
    ASSERT_DOUBLE_EQ(out.residual, 0.);
    ASSERT_EQ(before, ref.position);
    in.now_ns += kTick;
    in.raw_ns += kTick;
    line.prepare(in);
  }
}

TEST_F(LineTest, PartialRebasePreservesTheResidualWhileJoiningTheAxis)
{
  in.raw.x() = 0.;
  line.prepare(in);
  ASSERT_TRUE(update(observation(.20)).accepted);
  in.basis.corrected = true;
  in.basis.translation.y() = -.15;
  ++in.basis.revision;
  ++in.segment;
  Adjustment out;
  for (int i = 0; i < 400; ++i) {
    in.raw.x() = .005 * i;
    line.prepare(in);
    ref.position = {in.raw.x(), -.125 + .015 * in.raw.x(), 1.5};
    ref.velocity.setZero();
    ref.acceleration.setZero();
    out = line.apply(in, {}, ref.position.head<2>(), false, .3, .01, ref);
    ASSERT_TRUE(out.usable);
    ASSERT_NEAR(out.residual, .05, 1.e-12);
    if (in.raw.x() <= .10) {ASSERT_TRUE(out.neutral);}
    ASSERT_LE(std::abs(out.acceleration), .12001);
    ASSERT_DOUBLE_EQ(ref.position.x(), in.raw.x());
    in.now_ns += kTick;
    in.raw_ns += kTick;
  }
  EXPECT_NEAR(out.position, .05, .0001);
}

TEST_F(LineTest, LocalTapeBendDoesNotProduceFullLateralMotion)
{
  for (int i = 0; i < 400; ++i) {
    ASSERT_TRUE(update(observation(.006)).neutral);
  }
  for (int i = 0; i < 400; ++i) {
    const auto out = update(observation(.014));
    ASSERT_NEAR(out.residual, .014, 1.e-12);
    ASSERT_LT(std::abs(out.position), .003);
  }
  EXPECT_GT(ref.position.y(), 0.);
}

TEST_F(LineTest, GapTracksVehicleAndDirectionUncertaintyNotElapsedSeconds)
{
  ASSERT_TRUE(update(observation()).accepted);
  for (int i = 0; i < 3000; ++i) {update();}
  for (int i = 0; i < 300; ++i) {
    in.raw.x() += .006;
    in.raw.y() = .2 * (i + 1) / 300;
    auto out = update();
    ASSERT_NEAR(out.cross_track, .2 - in.raw.y(), 1.e-10);
    ASSERT_NEAR(out.residual, .2, 1.e-10);
    ASSERT_TRUE(out.usable);
  }
  EXPECT_NEAR(ref.position.y(), .2, .0001);
  in.raw.y() = .26;
  EXPECT_NEAR(update().cross_track, -.06, 1.e-10);
}

TEST_F(LineTest, ShortStripGivesNoLargeDistantHeadingUpdate)
{
  auto obs = observation(.03, .25);
  obs.geometry->span = .08;
  ASSERT_TRUE(update(obs).accepted);
  for (int i = 0; i < 100; ++i) {
    in.raw.x() += .006;
    const auto out = update();
    ASSERT_LE(out.acceleration, .02501);  // Initial motion is toward +Y.
    ASSERT_GE(out.acceleration, -.12001);  // Braking retains the ordinary limit.
  }
  EXPECT_NEAR(update().residual, .03, 1.e-9);
  for (int i = 0; i < 250; ++i) {in.raw.x() += .006; update();}
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, ShortStripFallbackBrakesBeforeCrossingTheOriginalRoute)
{
  // A 35 cm strip is in view for about 0.9 s at 1 m/s in the middle-strip SITL case.
  in.goal.x() = 13.;
  double peak = 0., minimum = 0.;
  Adjustment out;
  for (int i = 0; i < 650; ++i) {
    in.raw.x() = 1. + .01 * i;
    std::optional<Observation> frame;
    if (i <= 90 && i % 10 == 0) {
      frame = observation();
      frame->geometry->span = .34;
    }
    out = update(frame);
    peak = std::max(peak, out.position);
    minimum = std::min(minimum, out.position);
  }
  EXPECT_GT(peak, .05);
  EXPECT_GE(minimum, -.0015);  // At most one tick of the lateral speed envelope.
  EXPECT_TRUE(out.neutral);
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, SettlingToZeroRespectsTheActualJitteredTick)
{
  for (int phase : {0, 1}) {
    ++in.task;
    line.prepare(in);
    auto last = update(observation(.07));
    for (int i = 0; i < 200; ++i) {last = update();}
    in.raw.y() += .19;  // Discard the geometry while the lateral offset is nonzero.
    for (int i = 0; i < 400; ++i) {
      const auto tick = (i + phase) % 2 ? 16'000'000 : 4'000'000;
      auto out = update({}, false, tick);
      ASSERT_LE(std::abs(out.acceleration - last.acceleration), .8 * tick * 1.e-9 + 1.e-10);
      last = out;
    }
    EXPECT_TRUE(last.neutral);
  }
}

TEST_F(LineTest, FirstObservationDuringBrakingOnlySeedsTheReturn)
{
  in.goal.x() = 2.;
  for (int i = 0; i < 100; ++i) {
    in.raw.x() += .01;
    auto out = update(observation());
    ASSERT_TRUE(out.accepted && out.neutral);
  }
  ++in.segment;
  std::swap(in.start, in.goal);
  // Begin the return from rest with the real generator, without another camera frame.
  ReferenceGeneratorParameters parameters;
  parameters.trapezoidal.max_velocity_xy = 1.;
  parameters.trapezoidal.max_acceleration_xy = .35;
  parameters.trapezoidal.max_deceleration_xy = .40;
  auto generator = make_reference_generator(ReferenceGeneratorType::kTrapezoidalProfile, parameters);
  generator->reset(in.raw, 0., {0., 0., .9}, 0.);
  double peak = 0.;
  for (int i = 0; i < 550; ++i) {
    const auto nominal = generator->update(.01).control;
    in.raw = nominal.position;
    line.prepare(in);
    ref = nominal;
    auto out = line.apply(in, {}, in.raw.head<2>(), false, .3, .01, ref);
    ASSERT_TRUE(out.usable);
    ASSERT_NEAR(out.residual, -.20, 1.e-10);
    ASSERT_DOUBLE_EQ(ref.position.x(), nominal.position.x());
    ASSERT_DOUBLE_EQ(ref.velocity.x(), nominal.velocity.x());
    ASSERT_DOUBLE_EQ(ref.acceleration.x(), nominal.acceleration.x());
    // No full lateral launch on top of reversing thrust. Stay within half a tape
    // width over the first half of the measured cross-track distance.
    if (out.station <= .5 * std::abs(out.residual)) {
      ASSERT_LT(std::abs(out.position), .0075);
    }
    peak = std::max(peak, ref.position.y());
    in.now_ns += kTick;
    in.raw_ns += kTick;
  }
  EXPECT_GT(peak, .04);
}

TEST_F(LineTest, MissingMappingSuspendsButConfirmedRawResetForgets)
{
  auto obs = observation();
  ASSERT_TRUE(update(obs).accepted);
  in.basis.known = false;
  EXPECT_FALSE(update().usable);
  EXPECT_TRUE(line.history());
  in.basis.known = true;
  EXPECT_TRUE(update().usable);
  EXPECT_FALSE(update(obs).accepted);
  in.raw.y() += .4;
  EXPECT_FALSE(update().usable);
  EXPECT_FALSE(line.history());
  in.raw.y() = 0.;
  update();
  ASSERT_TRUE(update(observation()).accepted);
  in.basis.session = "new";
  EXPECT_FALSE(update().usable);
  EXPECT_FALSE(line.history());
  ASSERT_TRUE(update(observation()).accepted);
  in.raw_valid = false;
  EXPECT_FALSE(update().usable);
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, ResetDiscardsHistoryAndUnwindsWithinTheBrakingEnvelope)
{
  auto last = update(observation());
  for (int i = 0; i < 400; ++i) {last = update();}
  ASSERT_NEAR(last.position, .2, .0001);
  in.raw.y() -= .19;
  for (int i = 0; i < 400; ++i) {
    const auto out = update();
    ASSERT_FALSE(out.usable || line.history());
    ASSERT_LE(std::abs(out.position - last.position), .00151);
    ASSERT_LE(std::abs(out.velocity), .15);
    ASSERT_LE(std::abs(out.acceleration), .18);
    ASSERT_LE(std::abs(out.acceleration - last.acceleration), .00801);
    last = out;
  }
  EXPECT_TRUE(last.neutral);
}

TEST_F(LineTest, NoOldTaskLateFrameStaleRevisionOrOutOfOrderResult)
{
  auto stale = observation();
  for (int i = 0; i < 18; ++i) {update();}
  EXPECT_FALSE(update(stale).accepted);
  auto prior = observation();
  update();
  ASSERT_TRUE(update(observation()).accepted);
  EXPECT_FALSE(update(prior).accepted);
  auto old_leg = observation();
  in.segment++;
  EXPECT_FALSE(update(old_leg).accepted);
  auto old_revision = observation();
  in.basis.revision++;
  EXPECT_FALSE(update(old_revision).accepted);
  auto old_session = observation();
  old_session.session = "other";
  EXPECT_FALSE(update(old_session).accepted);
  auto old_task = observation();
  in.task++;
  EXPECT_FALSE(update(old_task).accepted);
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, StepUsesVehicleStationAndSettlesOntoOriginalWaypoint)
{
  in.goal.x() = 4.;
  auto prior = update(observation(), true);
  EXPECT_TRUE(prior.accepted);
  for (int i = 0; i < 1000; ++i) {
    in.raw.x() = std::min(4., 1. + .005 * i);
    const auto out = update(i == 160 ? std::optional<Observation>(observation(-.16)) :
        std::nullopt, true);
    ASSERT_NEAR(ref.position.x(), 4., 1.e-12);
    ASSERT_DOUBLE_EQ(ref.position.z(), .9);
    ASSERT_DOUBLE_EQ(ref.yaw, 1.23);
    ASSERT_LE(std::abs(out.velocity), .151);
    ASSERT_LE(std::abs(out.acceleration), .18001);
    ASSERT_LE(std::abs(out.position - prior.position), .00151);
    ASSERT_LE(std::abs(out.acceleration - prior.acceleration), .00801);
    if (i == 140) {EXPECT_GT(ref.position.y(), .12);}
    prior = out;
  }
  EXPECT_TRUE(prior.neutral);
  EXPECT_DOUBLE_EQ(ref.position.y(), 0.);
}
}  // namespace
}  // namespace onboard_control::line
