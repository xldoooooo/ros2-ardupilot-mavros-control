// Deterministic, camera-free tests of the production line consumer and its physical invariants.
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>

#include "onboard_control/line_reference.hpp"
#include "onboard_control/line_run.hpp"
#include "onboard_control/reference_generator.hpp"
#include "onboard_control/waypoint_arrival_tracker.hpp"
#include "onboard_control/waypoint_segment.hpp"

namespace onboard_control::line
{
namespace
{
constexpr std::int64_t kTick = 10'000'000;  // Match the production 100 Hz control timer.

TEST(LineRun, ReleaseStartsANewFrameIntervalWithoutChangingTheTask)
{
  using namespace std::chrono_literals;
  const line::Run::Time start{};
  line::Run run;
  EXPECT_FALSE(run.active());
  run.activate(start, {1., -2.});
  EXPECT_TRUE(run.active());
  EXPECT_EQ(run.task(), 1u);
  EXPECT_EQ(run.start(), Vec2(1., -2.));
  EXPECT_FALSE(run.stalled(start + 1s));
  EXPECT_TRUE(run.stalled(start + 1s + 1ns));
  run.fused(start + 2s, true);
  EXPECT_EQ(run.awaiting_release(), start + 2s);
  run.camera_released(start + 5s);
  EXPECT_FALSE(run.awaiting_release());
  EXPECT_FALSE(run.stalled(start + 6s));
  run.received_frame(start + 6s);
  EXPECT_FALSE(run.stalled(start + 7s));
  EXPECT_TRUE(run.stalled(start + 7s + 1ns));
  EXPECT_EQ(run.task(), 1u);
}

TEST(LineRun, CancelDuringHandoffAndFinishOnLastTag)
{
  using namespace std::chrono_literals;
  const line::Run::Time start{};
  line::Run run;
  run.activate(start, {1., 0.});
  run.fused(start + 1s, true);
  run.finish();
  EXPECT_FALSE(run.active());
  EXPECT_FALSE(run.awaiting_release());
  run.activate(start + 7s, {-1., 2.});
  EXPECT_EQ(run.task(), 2u);
  EXPECT_EQ(run.start(), Vec2(-1., 2.));
  EXPECT_FALSE(run.stalled(start + 8s));
  run.fused(start + 9s, false);
  EXPECT_FALSE(run.awaiting_release());
}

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

TEST_F(LineTest, SubthresholdMapMotionDoesNotRestartTheFinalLineServo)
{
  // Same 8 m profile and perfect tracker. Alternate the live projection every half second.
  using namespace std::chrono_literals;
  struct Trial {double shift; int stop;};
  for (const auto [shift, stop] : {Trial{0., 0}, Trial{.001, 4000}, Trial{.0025, 4000},
      Trial{.001, 2500}, Trial{.0025, 2500}})
  {
    ++in.task;
    in.raw.x() = 0.;
    in.goal = {8., 0.};
    WaypointSegment segment;
    segment.select(ReferenceGeneratorType::kTrapezoidalProfile);
    ReferenceGeneratorParameters parameters;
    parameters.trapezoidal.max_velocity_xy = 1.;
    parameters.trapezoidal.max_acceleration_xy = .35;
    parameters.trapezoidal.max_deceleration_xy = .4;
    segment.prepare(parameters);
    segment.anchor({{8., 0., .9}, 0.});
    segment.started(0, segment.initial_sample(in.raw, 0.));
    WaypointArrivalTracker arrival(1., 10);
    int complete = -1, reached = -1;
    double max_error = 0.;
    for (int i = 0; i < 4000; ++i) {
      const auto now = WaypointSegment::Time{} + i * 10ms;
      in.now_ns += kTick;
      in.raw_ns += kTick;
      in.goal.y() = i >= 400 && i < stop && (i / 50) % 2 == 0 ? shift : 0.;
      const WaypointSegment::Goal projection{{8., in.goal.y(), .9}, 0.};
      ASSERT_FALSE(segment.accept_retarget(now, projection, {.05, .035, 1.}));
      const auto & accepted = segment.accepted_goal();
      in.follow(accepted.line_start, accepted.position.head<2>());
      const auto sample = segment.advance(.01);
      auto nominal = sample.control;
      in.raw.x() = nominal.position.x();
      line.prepare(in);
      std::optional<Observation> obs;
      if (!i) {
        obs = observation(0.);
        obs->geometry->anchor = Anchor{obs->geometry->point, obs->geometry->direction};
      }
      const auto a = line.apply(in, obs, in.raw.head<2>(), false, .3, .01, nominal);
      ASSERT_TRUE(a.mapped && !a.guard);
      max_error = std::max(max_error, std::abs(nominal.position.y()));
      const bool finished = sample.finished && a.settled;
      if (complete < 0 && finished) {complete = i;}
      const bool candidate = finished && (in.raw.head<2>() - a.goal).norm() < .3 &&
        (in.raw.head<2>() - a.observed_goal).norm() < .3;
      if (arrival.update(now, candidate, candidate, .3) == WaypointArrivalState::kReached) {
        reached = i;
        break;
      }
    }
    std::cout << "line shift=" << shift << " stop=" << stop << " complete=" << complete
              << " arrived=" << reached << " retries=" << arrival.failure_count()
              << " peak_y=" << max_error << '\n';
    EXPECT_EQ(complete, 1067);
    EXPECT_EQ(reached, 1097);
    EXPECT_EQ(arrival.failure_count(), 0);
    EXPECT_NEAR(max_error, 0., 1.e-12);
  }
}

TEST_F(LineTest, AcceptedLegFencesOldRepliesAndKeepsTheLiveProjection)
{
  auto obs = observation(.12);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).mapped);
  const auto old = observation(.15);
  // A subthreshold projection changes the live along-track goal, never the commanded one.
  in.start = {.02, .01};
  in.goal = {8.02, .01};
  in.follow({0., 0.}, {8., 0.});
  auto a = update();
  EXPECT_FALSE(a.guard);
  EXPECT_TRUE(a.goal.isApprox(Vec2(8., .12)));
  EXPECT_TRUE(a.observed_goal.isApprox(Vec2(8.02, .12)));
  EXPECT_EQ(in.generation, old.generation);
  // An accepted translation replaces both endpoints; a queued reply still belongs to the old leg.
  in.start = {.12, .01};
  in.goal = {8.12, .01};
  in.follow(in.start, in.goal);
  a = update(old);
  EXPECT_FALSE(a.guard || a.accepted);
  EXPECT_GT(in.generation, old.generation);
  EXPECT_TRUE(a.goal.isApprox(Vec2(8.12, .12)));
  in.goal = {.12, 8.01};
  EXPECT_TRUE(update().guard);
}

/** An accepted reorientation changes coordinates, never a physical servo state. */
TEST_F(LineTest, SameLegTurnAndReversalPreserveWorldCorrection)
{
  auto obs = observation(.30);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).mapped);
  for (int i = 0; i < 50; ++i) {update();}
  const auto before = ref;
  ASSERT_GT(before.position.y(), .005);
  ASSERT_GT(before.velocity.y(), .01);
  ASSERT_GT(before.acceleration.y(), .01);
  for (const double degrees : {2.2, 180., -2.2, 0.}) {
    // No integration time passes between the two representations of the same correction.
    const double angle = degrees * std::acos(-1.) / 180.;
    in.start = in.goal - 8. * Vec2(std::cos(angle), std::sin(angle));
    const auto a = update({}, false, 0);
    ASSERT_TRUE(a.mapped && !a.guard);
    EXPECT_LT((ref.position - before.position).norm(), 1.e-12);
    EXPECT_LT((ref.velocity - before.velocity).norm(), 1.e-12);
    EXPECT_LT((ref.acceleration - before.acceleration).norm(), 1.e-12);
  }
  in.start = in.goal;
  EXPECT_TRUE(update().guard);
}

/** A directionless leg cannot keep a signed correction for a later recovery. */
TEST_F(LineTest, DegenerateAxisDoesNotResurrectLocalCorrection)
{
  ASSERT_TRUE(update(observation()).accepted);
  for (int i = 0; i < 50; ++i) {update();}
  ASSERT_GT(ref.position.y(), .005);
  in.start = in.goal;
  const auto short_leg = update();
  EXPECT_FALSE(short_leg.guard);
  EXPECT_TRUE(short_leg.neutral);
  in.start.setZero();
  in.basis.known = true;
  EXPECT_TRUE(update({}, false, 0).neutral);
}

TEST_F(LineTest, PendingProjectionCannotHideAnExcessiveLateralCorrection)
{
  ++in.task;
  in.raw.y() = 1.29;
  line.prepare(in);
  auto obs = observation(in.raw.y());
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).mapped);
  in.start = {0., -.02};
  in.goal = {8., -.02};
  in.follow({0., 0.}, {8., 0.});
  const auto a = update();
  EXPECT_TRUE(a.guard);
  EXPECT_EQ(a.reason, "巡线参考超出验证范围");
}

TEST_F(LineTest, TapeWidthSetsDeadbandWithoutHidingTheMeasuredResidual)
{
  auto obs = observation(.020);
  obs.geometry->tape_width_m = 0.;
  EXPECT_FALSE(update(obs).accepted);
  for (int i = 0; i < 100; ++i) {
    obs = observation(.020);
    obs.geometry->tape_width_m = .048;
    const auto out = update(obs);
    ASSERT_TRUE(out.accepted);
    EXPECT_NEAR(out.residual, .020, 1.e-10);
    EXPECT_DOUBLE_EQ(out.position, 0.);
  }
  for (int i = 0; i < 100; ++i) {update(observation(.020));}
  EXPECT_GT(ref.position.y(), 0.);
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

/** A host rewind reopens the same leg, even when the device clock keeps progressing. */
TEST_F(LineTest, HostRewindFencesQueuedRepliesAndReopensTheSameStamp)
{
  for (const auto rewind : {1, 1'000'000, 30'000'000, 100'000'000, 250'000'000, 250'000'001}) {
    ++in.task;
    in.now_ns += 500'000'000;
    in.raw_arrival_ns = in.now_ns;
    in.raw_ns += kTick;
    line.prepare(in);
    const auto queued = observation();
    in.now_ns -= rewind;
    in.raw_arrival_ns = in.now_ns;
    in.raw_ns += kTick;
    line.prepare(in);
    EXPECT_GT(in.generation, queued.generation);
    EXPECT_TRUE(update(observation(), false, 0).accepted);
    in.now_ns = in.raw_arrival_ns = queued.stamp_ns;
    in.raw_ns += kTick;
    EXPECT_FALSE(update(queued, false, 0).accepted);
    EXPECT_TRUE(update(observation(), false, 0).accepted);
  }
}

/** A delayed control tick can mask a rewind of the raw callback clock. */
TEST_F(LineTest, ReceiptOnlyRewindFencesImagesAndKeepsTheMappedGuard)
{
  in.raw_arrival_ns = in.now_ns;
  line.prepare(in);
  auto obs = observation();
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).mapped);
  --in.raw_arrival_ns;
  line.prepare(in);
  EXPECT_GT(in.generation, obs.generation);
  EXPECT_TRUE(update().mapped);
  in.now_ns = obs.stamp_ns - 1;
  EXPECT_TRUE(update().guard);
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

TEST_F(LineTest, SustainedFiveDegreeLineKeepsMappedGoalAcrossBlindTurn)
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
      in.raw = {x, leg && !i ? 13. * std::sin(angle) : sign * last.position, 1.};
      if (leg && !i) {
        const Vec2 origin = line.generator_start(in, ref.position.head<2>());
        ASSERT_NEAR((origin - in.start).norm(), 0., 1.e-10);
      }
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
      ASSERT_FALSE(a.guard);
      ASSERT_GE(ref.position.y(), -.003);
      if (x >= 11.) {
        ASSERT_TRUE(a.mapped);
        ASSERT_NEAR(ref.position.x(), x * std::cos(angle), .004);
        ASSERT_NEAR(ref.position.y(), x * std::sin(angle), .015);
      }
      if (x >= 5. && x <= 7.) {
        ASSERT_NEAR(ref.position.y(), x * slope, .035);
      }
      peak = std::max(peak, ref.position.y());
      last = a;
      in.now_ns += kTick;
      in.raw_ns += kTick;
    }
    EXPECT_NEAR(peak, 13. * std::sin(angle), .015);
    EXPECT_TRUE(last.settled);
    EXPECT_NEAR(last.goal.x(), in.goal.x() * std::cos(angle), 1.e-10);
    EXPECT_NEAR(last.goal.y(), in.goal.x() * std::sin(angle), 1.e-10);
    EXPECT_NEAR((ref.position.head<2>() - last.goal).norm(), 0., 1.e-10);
    std::swap(in.start, in.goal);
    ++in.segment;
  }
}

TEST_F(LineTest, VerifiedOffsetIsRawAndBoundedAcrossTagRevisionAndReset)
{
  in.goal = {30., 0.};
  in.raw.y() = 1.2;
  line = Reference{};
  line.prepare(in);
  auto obs = observation(1.2);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).accepted);
  for (int i = 0; i < 1500; ++i) {
    ASSERT_LE(std::abs(update().position), 1.32);
  }
  EXPECT_NEAR(ref.position.y(), 1.20, .001);
  in.basis.corrected = true;
  in.basis.translation.y() = -1.2;
  ++in.basis.revision;
  for (int i = 0; i < 1500; ++i) {
    ASSERT_NEAR(update().residual, 0., 1.e-10);
  }
  EXPECT_TRUE(update().neutral);
  in.basis.session = "new";
  EXPECT_TRUE(update().neutral);
  EXPECT_FALSE(line.history());
}

TEST_F(LineTest, FrozenFitReprojectsWithActualRotationAndPartialTranslation)
{
  const double angle = -.087;
  auto obs = observation(.12, angle);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).mapped);
  in.basis.corrected = true;
  in.basis.yaw = -angle;
  in.basis.translation = {.6, -.15};
  ++in.basis.revision;
  const double y = in.basis.point(obs.geometry->point).y();
  auto a = update();
  EXPECT_NEAR(a.goal.y(), y, 1.e-10);
  for (int i = 0; i < 500; ++i) {a = update();}
  EXPECT_NEAR(a.position, y, .0003);
  EXPECT_NEAR(a.longitudinal, 0., .0003);
  EXPECT_FALSE(a.guard);
  ++in.task;
  a = update();
  EXPECT_FALSE(a.mapped || a.guard);
  EXPECT_EQ(a.goal, in.goal);
}

TEST_F(LineTest, CameraHandoffKeepsTheMappedJoinAndSuspendsOnlyTheLocalResidual)
{
  auto obs = observation(.20);
  obs.geometry->anchor = Anchor{{1., .15}, Vec2::UnitX()};
  ASSERT_TRUE(update(obs).mapped);
  in.basis.corrected = true;
  in.basis.translation.y() = -.12;
  ++in.basis.revision;
  ++in.segment;
  in.start = in.goal;
  in.goal = {12., 0.};
  in.waiting_camera = true;
  const Vec2 start = line.generator_start(in, {8., .04});
  ASSERT_NEAR(start.y(), .01, 1.e-10);
  for (int i = 0; i < 200; ++i) {
    const auto a = update();
    ASSERT_TRUE(a.mapped && !a.guard);
    ASSERT_NEAR(a.position, .03, 1.e-10);
  }
  in.waiting_camera = false;
  for (int i = 0; i < 400; ++i) {update();}
  EXPECT_NEAR(ref.position.y(), .08, .0003);
}

TEST_F(LineTest, SearchRetainsResidualAndMappingThroughAReversalAndImageGap)
{
  auto initial = observation(.15);
  initial.geometry->anchor = Anchor{{1., .10}, Vec2::UnitX()};
  ASSERT_TRUE(update(initial).mapped);
  while (in.raw.x() < 7.9) {in.raw.x() += .01; update();}
  for (int i = 0; i < 500; ++i) {update();}
  ASSERT_NEAR(ref.position.y(), .10, .001);
  in.searching = true;
  auto next = observation(.15);
  next.geometry->anchor = initial.geometry->anchor;
  ASSERT_TRUE(update(next).accepted);
  for (int i = 0; i < 800; ++i) {
    in.raw.x() += i < 400 ? .001 : -.001;
    const auto a = update();
    ASSERT_TRUE(a.mapped && a.usable && !a.guard);
    ASSERT_NEAR(a.residual, .15, 1.e-9);
    if (i > 350) {ASSERT_NEAR(ref.position.y(), .15, .001);}
  }
}

TEST_F(LineTest, ChallengerCanRevokeConfirmedFitAndRelearn)
{
  auto obs = observation(.15);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).mapped);
  for (int i = 0; i < 300; ++i) {update();}
  auto conflict = observation();
  conflict.geometry.reset();
  conflict.unresolved = true;
  EXPECT_FALSE(update(conflict).guard);
  auto a = update(observation(.01));
  EXPECT_FALSE(a.guard || a.mapped);
  EXPECT_NEAR(a.position, .15, .001);
  for (int i = 0; i < 400; ++i) {a = update();}
  EXPECT_NEAR(a.position, 0., .001);
  obs = observation(-.06);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  EXPECT_NEAR(update(obs).goal.y(), -.06, 1.e-9);
}

TEST_F(LineTest, DisputedFitAndExcessiveBlindDistanceStopMappedTravel)
{
  in.goal.x() = 25.;
  for (bool conflict : {false, true}) {
    ++in.task;
    in.raw.x() = 1.;
    line.prepare(in);
    auto obs = observation(.12);
    obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
    ASSERT_TRUE(update(obs).mapped);
    Adjustment a;
    for (int i = 1; i <= 1800; ++i) {
      in.raw.x() += .01;
      auto sample = observation(.12);
      // Carrying forward an old fit never refreshes independent support.
      if (conflict) {
        sample.geometry.reset();
        sample.unresolved = true;
      } else {
        sample.geometry->anchor = obs.geometry->anchor;
      }
      a = update(sample);
      if (a.guard) {break;}
    }
    ASSERT_TRUE(a.guard);
    EXPECT_NEAR(in.raw.x(), conflict ? 2.21 : 17., .02);
  }
}

TEST_F(LineTest, ACameraOutageDoesNotConfirmAConflict)
{
  auto obs = observation(.12);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).mapped);
  for (int i = 0; i < 2; ++i) {
    obs = observation();
    obs.geometry.reset();
    obs.unresolved = true;
    ASSERT_FALSE(update(obs).guard);
    for (int j = 0; j < 150; ++j) {
      in.raw.x() += .01;
      ASSERT_FALSE(update().guard);
    }
  }
}

TEST_F(LineTest, StepCorrectionDoesNotExtrapolateToTheGoalWhileStationary)
{
  const double angle = .08;
  auto obs = observation(std::tan(angle), angle);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs, true).mapped);
  for (int i = 0; i < 500; ++i) {
    const auto a = update({}, true);
    ASSERT_NEAR(a.task_offset.y(), std::tan(angle), 1.e-10);
    ASSERT_FALSE(a.settled || a.guard);
  }
  ASSERT_NEAR(ref.position.y(), std::tan(angle), .0003);
  Adjustment a;
  for (int i = 0; i < 1500; ++i) {
    in.raw.x() = std::min(8. * std::cos(angle), 1. + .008 * i);
    a = update({}, true);
    ASSERT_FALSE(a.guard);
  }
  EXPECT_TRUE(a.settled);
  EXPECT_NEAR((ref.position.head<2>() - a.goal).norm(), 0., 1.e-10);
}

TEST_F(LineTest, MappedReferenceCannotReturnBlindlyAfterResetOrLeaveTheEnvelope)
{
  for (double offset : {.50, 1.5}) {
    ++in.task;
    in.raw.y() = offset;
    line.prepare(in);
    auto obs = observation(offset);
    obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
    ASSERT_EQ(update(obs).guard, offset > 1.3);
    in.raw.y() += .4;
    EXPECT_TRUE(update().guard);
    EXPECT_FALSE(line.history());
  }
}

/** A dropped duplicate may still carry evidence of a discontinuous raw frame. */
TEST_F(LineTest, ReplayedRawJumpStillGuardsTheMappedFrame)
{
  auto obs = observation(0.);
  obs.geometry->anchor = Anchor{obs.geometry->point, obs.geometry->direction};
  ASSERT_TRUE(update(obs).accepted);
  in.raw_ns -= kTick;
  in.repeated_jump = true;
  EXPECT_TRUE(update().guard);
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
