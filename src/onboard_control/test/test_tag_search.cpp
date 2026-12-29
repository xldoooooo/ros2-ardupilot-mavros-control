/** @file test_tag_search.cpp
 * @brief Exercise watch fencing, approach memory, braking and fresh rechecks without ROS.
 */
#include <chrono>
#include <gtest/gtest.h>

#include "onboard_control/tag_search.hpp"

namespace onboard_control::tag
{
namespace
{
using namespace std::chrono_literals;
using Action = Search::Action;
const Time t0{10s};

class TagVisit : public ::testing::Test
{
protected:
  Search search;
  Parameters config{.15, .12, .25, .25, .125, .1, 4., .5, 1., .04, .025};
  VehicleKinematics vehicle;
  ControlReference reference;
  RawObservation raw;

  void SetUp() override
  {
    reference.position = vehicle.position = {1., 0., 1.};
    search.begin_task(true);
    search.prepare(4, {0., 0., 1.}, reference.position, {}, config);
    search.start_watch(0, 9, 1);
    raw.raw_valid = raw.basis.known = true;
    raw.basis.session = "session";
    raw.basis.revision = 7;
  }

  /** The raw and image clocks are equal here, so no scheduling jitter enters the gate. */
  void frame(std::chrono::nanoseconds offset, bool visible)
  {
    raw.raw_ns = raw.now_ns = raw.raw_arrival_ns = offset.count();
    search.append(raw, "service", true);
    ASSERT_TRUE(search.admit_frame(search.visit().token, 4, ""));
    search.observe(raw.now_ns, raw.now_ns, visible);
  }

  Search::Decision tick(std::chrono::nanoseconds offset, bool blocked = false)
  {
    return search.decide(t0 + offset, offset.count(), config, {vehicle, reference, .3, .1, blocked});
  }
};

TEST_F(TagVisit, WatchAndEpochFenceEveryVisit)
{
  EXPECT_EQ(search.visit().token, "0/9/1");
  EXPECT_TRUE(search.renewal_due(t0));
  search.watch_sent(t0);
  EXPECT_FALSE(search.renewal_due(t0 + 200ms - 1ns));
  EXPECT_TRUE(search.renewal_due(t0 + 200ms));
  frame(10ms, true);
  frame(20ms, true);
  EXPECT_TRUE(search.visit().evidence.seen_enroute);
  EXPECT_FALSE(search.admit_frame("wrong", 4, "error"));
  EXPECT_FALSE(search.admit_frame(search.visit().token, 5, "error"));
  EXPECT_EQ(search.visit().evidence.hits, 2);
  EXPECT_FALSE(search.admit_frame(search.visit().token, 4, "error"));
  EXPECT_EQ(search.visit().evidence.hits, 0);
  EXPECT_EQ(search.visit().evidence.error, "error");
  search.arrive(t0, raw.now_ns, reference.position);
  EXPECT_FALSE(search.invalid(t0 + 4s, config, 7, "session", "service"));
  raw.basis.revision = 8;
  search.append(raw, "service", true);
  EXPECT_FALSE(search.visit().evidence.seen_enroute);
  EXPECT_TRUE(search.visit().evidence.raw.empty());
  EXPECT_STREQ(search.invalid(t0 + 4s, config, 7, "session", "service"), "Odin raw 或定位基准失效");
  EXPECT_STREQ(search.invalid(t0 + 4s + 1ns, config, 7, "session", "service"), "搜索超时");
  search.failed("lost");
  EXPECT_TRUE(search.release_watch());
  EXPECT_FALSE(search.release_watch());
  search.end_visit();
  EXPECT_FALSE(search.active());
  EXPECT_EQ(search.failure(), "Tag 4：lost");
  search.begin_task(true);
  EXPECT_TRUE(search.failure().empty());
}

TEST_F(TagVisit, EnrouteHitsChooseDirectionButCannotAuthorizeSampling)
{
  frame(10ms, true);
  frame(20ms, true);
  search.arrive(t0 + 20ms, raw.now_ns, reference.position);
  EXPECT_EQ(tick(20ms).action, Action::Wait);
  frame(50ms, false);
  frame(100ms, false);
  EXPECT_EQ(tick(120ms - 1ns).action, Action::Wait);
  ASSERT_EQ(tick(120ms).action, Action::Move);
  const auto stop = search.next_stop(config);
  ASSERT_TRUE(stop);
  EXPECT_DOUBLE_EQ(*stop, -.125);
  EXPECT_EQ(tick(600ms).action, Action::Move);
  EXPECT_EQ(tick(600ms + 1ns).action, Action::Fail);
}

TEST_F(TagVisit, MovingHitsBrakeAndOnlyFreshStoppedImagesPermitSampling)
{
  search.arrive(t0, 0, reference.position);
  frame(50ms, false);
  frame(100ms, false);
  ASSERT_EQ(tick(100ms).action, Action::Move);
  const auto stop = search.next_stop(config);
  ASSERT_TRUE(stop);
  EXPECT_DOUBLE_EQ(*stop, .125);
  search.create_motion(ReferenceGeneratorType::kStepPosition, {}, config);
  search.move(reference.position, *stop, 0.);
  EXPECT_TRUE(search.has_motion());
  EXPECT_DOUBLE_EQ(search.visit().target.x(), 1.125);
  const auto sample = search.advance(.01);
  EXPECT_EQ(search.measure(reference.position).control.position, sample.control.position);
  frame(150ms, true);
  frame(200ms, true);
  EXPECT_EQ(tick(200ms, true).action, Action::Follow);
  EXPECT_EQ(tick(200ms).action, Action::Brake);
  EXPECT_EQ(search.visit().phase, Phase::Braking);
  search.resume(reference);
  EXPECT_EQ(search.visit().phase, Phase::Moving);
  EXPECT_FALSE(search.settled(t0 + 200ms, true, true, reference, vehicle.position, .025, .1));
  EXPECT_FALSE(search.settled(t0 + 300ms, true, false, reference, vehicle.position, .025, .1));
  EXPECT_FALSE(search.settled(t0 + 400ms, true, true, reference, vehicle.position, .025, .1));
  EXPECT_TRUE(search.settled(t0 + 500ms, true, true, reference, vehicle.position, .025, .1));
  search.recheck(t0 + 500ms, 500'000'000);
  EXPECT_EQ(tick(500ms).action, Action::Wait);
  frame(550ms, true);
  EXPECT_EQ(tick(550ms).action, Action::Wait);
  frame(600ms, true);
  EXPECT_EQ(tick(600ms).action, Action::Sample);
  EXPECT_TRUE(search.searched());
  EXPECT_FALSE(search.has_motion());
  EXPECT_FALSE(search.admit_frame(search.visit().token, 4, ""));
}
}  // namespace
}  // namespace onboard_control::tag
