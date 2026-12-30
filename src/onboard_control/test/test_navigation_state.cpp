/** @file test_navigation_state.cpp
 * @brief Observe driver identity, transform admission and recovery with a deterministic clock.
 */
#include <gtest/gtest.h>

#include "onboard_control/navigation_state.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
using Flight = NavigationState::Flight;
constexpr Flight ground{false, false, false}, armed{true, false, false};
const std::string map_status =
  R"({"mode":"map","map_path":"a","session_id":"s","localized":true,"tf_age_seconds":2})";
const std::string odom_status =
  R"({"mode":"odom","map_path":"","session_id":"s2","localized":false,"tf_age_seconds":null})";
NavigationState::Time time_now;
NavigationState::Time now() {return time_now;}
}  // namespace

TEST(NavigationState, DriverAndTfHaveIndependentAgeLimits)
{
  NavigationState state({}, now);
  time_now = NavigationState::Time{} + 10s;
  std::string reason;
  EXPECT_TRUE(state.driver_ready(now(), reason));
  EXPECT_EQ(state.frame(), "odom");
  state.observe_transform({}, Eigen::Vector3d::Zero(), std::nullopt, ground);
  EXPECT_EQ(state.frame(), "map");
  EXPECT_FALSE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "等待 Odin 重定位运行状态");
  state.observe_status(map_status, ground);
  EXPECT_TRUE(state.driver_ready(now() + 3s, reason));
  EXPECT_FALSE(state.driver_ready(now() + 3s + 1ns, reason));
  EXPECT_EQ(reason, "等待 Odin 重定位运行状态");
  time_now += 3s;
  state.observe_status(map_status, ground);
  EXPECT_TRUE(state.driver_ready(now() + 2s, reason));
  EXPECT_FALSE(state.driver_ready(now() + 2s + 1ns, reason));
  EXPECT_EQ(reason, "Odin 地图定位关系无效或超时");
  state.observe_transform({}, Eigen::Vector3d::Zero(), std::nullopt, ground);
  state.observe_status(
    R"({"mode":"map","map_path":"a","session_id":"s","localized":true,"tf_age_seconds":5})", ground);
  EXPECT_TRUE(state.driver_ready(now(), reason));
  EXPECT_FALSE(state.driver_ready(now() + 1ns, reason));
  EXPECT_EQ(reason, "Odin 地图定位关系无效或超时");
}

TEST(NavigationState, InvalidTfDoesNotEraseArmedBaselineAndRefreshLatchesTransforms)
{
  NavigationState state({}, now);
  time_now = NavigationState::Time{} + 10s;
  state.observe_status(map_status, ground);
  const Eigen::Vector3d origin(.1, -.05, .2), position(0., 0., 1.);
  NavigationTransform tf;
  tf.translation.x() = 1000.;
  state.observe_transform(tf, position, origin, ground);
  EXPECT_EQ(state.task_to_local().translation, Eigen::Vector3d::Zero());
  state.refresh_transform(origin);
  EXPECT_EQ(state.task_to_local().translation, tf.translation + origin);
  state.on_arm();
  NavigationTransform invalid;
  invalid.rotation.coeffs().setZero();
  state.observe_transform(invalid, position, origin, armed);
  EXPECT_EQ(state.task_to_local().translation, tf.translation + origin);
  state.refresh_transform(origin);
  EXPECT_EQ(state.task_to_local().translation, Eigen::Vector3d::Zero());
  tf.translation.x() += 3.;
  state.observe_transform(tf, position, origin, armed);
  std::string reason;
  EXPECT_FALSE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "Odin 重定位修正跳变超过配置范围，请落地后重新确认定位");
  tf.translation.x() -= 3.;
  state.observe_transform(tf, position, origin, armed);
  EXPECT_FALSE(state.driver_ready(now(), reason));
  state.on_disarm();
  EXPECT_TRUE(state.driver_ready(now(), reason));
}

TEST(NavigationState, AirborneStartupCanLearnOnlyTheFirstActualDriverIdentity)
{
  NavigationState state({}, now);
  time_now = NavigationState::Time{} + 10s;
  std::string reason;
  state.on_arm(true);
  EXPECT_THROW(state.observe_status("{}", armed), std::exception);
  state.observe_status(map_status, armed);
  EXPECT_FALSE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "Odin 地图定位关系无效或超时");
  state.observe_transform({}, Eigen::Vector3d::Zero(), std::nullopt, armed);
  EXPECT_TRUE(state.driver_ready(now(), reason));
  state.observe_status(odom_status, armed);
  EXPECT_FALSE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "飞行中禁止改变 Odin 工作模式、地图或设备会话");
  state.observe_status(map_status, armed);
  EXPECT_FALSE(state.driver_ready(now(), reason));
}

TEST(NavigationState, LateFirstOdomHeartbeatOnlyBindsTheExistingLocalFrame)
{
  NavigationState state({}, now);
  state.on_arm();
  state.observe_status(odom_status, {true, true, true, true});
  std::string reason;
  EXPECT_TRUE(state.driver_ready(now(), reason));
  EXPECT_FALSE(state.identity_changed());
  EXPECT_TRUE(state.driver_silent(now() + 4s));
  EXPECT_TRUE(state.driver_ready(now() + 4s, reason));
  state.observe_status(map_status, armed);
  EXPECT_TRUE(state.identity_changed());
}

TEST(NavigationState, NormalArmingOrKnownDriverKeepsTheOriginalFrameLock)
{
  for (const bool cold : {false, true}) {
    NavigationState state({}, now);
    if (cold) {state.observe_status(odom_status, ground);}
    state.on_arm(cold);
    state.observe_status(map_status, armed);
    std::string reason;
    EXPECT_FALSE(state.driver_ready(now(), reason));
    EXPECT_EQ(reason, "飞行中禁止改变 Odin 工作模式、地图或设备会话");
  }
}

TEST(NavigationState, ArmedIdentityAndRestartTakePrecedenceOverHold)
{
  NavigationState state({}, now);
  time_now = NavigationState::Time{} + 10s;
  state.observe_status(map_status, ground);
  state.observe_transform({}, Eigen::Vector3d::Zero(), std::nullopt, ground);
  state.on_arm();
  state.start_hold(now());
  std::string reason;
  EXPECT_FALSE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "定位保护已取消任务，等待定位恢复");
  EXPECT_TRUE(state.driver_ready(now(), reason, true));
  EXPECT_EQ(state.hold_seconds(now() + 500ms), .5);
  state.observe_status(odom_status, armed);
  EXPECT_TRUE(state.needs_protection());
  EXPECT_FALSE(state.driver_ready(now(), reason, true));
  EXPECT_EQ(reason, "飞行中禁止改变 Odin 工作模式、地图或设备会话");
  state.switch_started();
  EXPECT_FALSE(state.driver_ready(now(), reason, true));
  EXPECT_EQ(reason, "定位模式正在重启切换，等待机载服务重新连接");
  state.switch_failed();
  state.on_disarm();
  EXPECT_FALSE(state.needs_protection());
  EXPECT_FALSE(state.hold_seconds(now()));
  EXPECT_TRUE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "odom 本地任务坐标");
}

/** Even malformed fields after a valid identity cannot mutate or refresh accepted state. */
TEST(NavigationState, RejectedStatusDoesNotRenewOrReplaceTheFrame)
{
  NavigationState state({}, now);
  const auto start = time_now = NavigationState::Time{} + 10s;
  state.observe_status(map_status, ground);
  state.observe_transform({}, Eigen::Vector3d::Zero(), std::nullopt, ground);
  state.on_arm();
  time_now += 2s;
  std::string reason;
  for (const std::string tail : {
    R"("localized":false)", R"("tf_age_seconds":0)",
    R"("localized":false,"connected":"yes","tf_age_seconds":0)",
    R"("localized":1,"tf_age_seconds":0)", R"("localized":true,"tf_age_seconds":"0")"})
  {
    const std::string bad = R"({"mode":"odom","map_path":"","session_id":"next",)" + tail + "}";
    EXPECT_THROW(state.observe_status(bad, armed), std::exception);
    EXPECT_EQ(state.frame(), "map");
    EXPECT_EQ(state.map(), "a");
    EXPECT_TRUE(state.driver_ready(now(), reason)) << reason;
  }
  EXPECT_FALSE(state.driver_ready(start + 3s + 1ns, reason));
  EXPECT_EQ(reason, "等待 Odin 重定位运行状态");
  state.on_disarm();
  state.observe_status(odom_status, ground);
  EXPECT_TRUE(state.driver_ready(now(), reason));
  EXPECT_EQ(state.frame(), "odom");
}

TEST(NavigationState, UnknownIdentityAndDisconnectedMapCannotPassAdmission)
{
  NavigationState state({}, now);
  time_now = NavigationState::Time{} + 10s;
  state.observe_status(map_status, ground);
  EXPECT_THROW(state.observe_status(
    R"({"mode":"bad","map_path":"b","session_id":"s"})", ground), std::invalid_argument);
  EXPECT_EQ(state.frame(), "map");
  EXPECT_EQ(state.map(), "a");
  state.observe_status(
    R"({"mode":"map","map_path":"a","session_id":"s","localized":true,"connected":false,"tf_age_seconds":0})",
    ground);
  std::string reason;
  EXPECT_FALSE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "Odin 地图尚未定位成功");
  state.observe_status(
    R"({"mode":"map","map_path":"a","session_id":"s","localized":true,"tf_age_seconds":-1})", ground);
  state.observe_transform({}, Eigen::Vector3d::Zero(), std::nullopt, ground);
  EXPECT_FALSE(state.driver_ready(now(), reason));
  EXPECT_EQ(reason, "Odin 地图定位关系无效或超时");
}
}  // namespace onboard_control
