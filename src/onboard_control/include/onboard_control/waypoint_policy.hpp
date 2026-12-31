/** @file waypoint_policy.hpp
 * @brief Waypoint strategy compatibility and per-request reference limits, independent of node state.
 */
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <guided_interfaces/srv/execute_waypoints.hpp>

#include "onboard_control/reference_generator.hpp"

namespace onboard_control
{
inline constexpr auto kLineFollow = guided_interfaces::srv::ExecuteWaypoints::Request::STRATEGY_LINE_FOLLOW;

/** Planner-native readback (4) is never a valid request. */
constexpr bool known_waypoint_method(std::uint8_t method)
{
  using Request = guided_interfaces::srv::ExecuteWaypoints::Request;
  static_assert(static_cast<std::uint8_t>(ReferenceGeneratorType::kPathFollow) == Request::REFERENCE_PATH_FOLLOW);
  return method <= Request::REFERENCE_JERK_LIMITED_S_CURVE || method == Request::REFERENCE_PATH_FOLLOW;
}

/** Line following uses the straight profile and does not require a planner. */
constexpr bool uses_avoidance(std::uint8_t strategy)
{
  using Request = guided_interfaces::srv::ExecuteWaypoints::Request;
  return strategy == Request::STRATEGY_AVOID || strategy == Request::STRATEGY_HOVER_ON_OBSTACLE;
}

/** Keep the first refusal common to takeoff and waypoint requests. Each caller owns its lock check. */
inline bool validate_waypoint_configuration(
  std::uint8_t strategy, std::uint8_t line_protocol, std::uint8_t generator, std::uint8_t tracking,
  std::uint8_t motion_guard, std::string & reason)
{
  using Request = guided_interfaces::srv::ExecuteWaypoints::Request;
  if (strategy > kLineFollow || !known_waypoint_method(generator) ||
    tracking > Request::TRACKING_TRAJECTORY_PD_DOB)
  {
    reason = "未知航点策略、参考生成器或跟踪器";
    return false;
  }
  if (strategy == kLineFollow && line_protocol != Request::LINE_FOLLOW_PROTOCOL) {
    reason = "巡线协议未确认或版本不匹配，请同步更新地面站与机载接口";
    return false;
  }
  if (motion_guard > Request::MOTION_GUARD_ENFORCE ||
    (uses_avoidance(strategy) && motion_guard != Request::MOTION_GUARD_MONITOR))
  {
    reason = "运动保护模式无效，只有直线或巡线允许选择运动保护";
    return false;
  }
  if (generator == Request::REFERENCE_PATH_FOLLOW &&
    (uses_avoidance(strategy) || tracking != Request::TRACKING_TRAJECTORY_PD_DOB))
  {
    reason = "路径跟随仅支持直线或巡线，须使用带加速度前馈的轨迹PD+DOB";
    return false;
  }
  if (uses_avoidance(strategy) && generator == Request::REFERENCE_STEP_POSITION) {
    reason = "避障任务需要平滑参考，不能选择位置阶跃";
    return false;
  }
  if (strategy == Request::STRATEGY_AVOID && tracking != Request::TRACKING_TRAJECTORY_PD_DOB) {
    reason = "自主避障必须选择轨迹PD+DOB以执行规划p/v/a参考";
    return false;
  }
  return true;
}

/** Only autonomous avoidance overrides the straight profile with the planner's native limits. */
inline ReferenceGeneratorParameters waypoint_reference_parameters(
  std::uint8_t strategy, const ReferenceGeneratorParameters & straight,
  const std::array<double, 4> & limits)
{
  auto parameters = straight;
  if (strategy != guided_interfaces::srv::ExecuteWaypoints::Request::STRATEGY_AVOID) {return parameters;}
  const auto apply = [&limits](auto & profile) {
    profile.max_velocity_xy = limits[0];
    profile.max_velocity_z = limits[1];
    profile.max_acceleration_xy = limits[2];
    profile.max_acceleration_z = limits[3];
  };
  apply(parameters.second_order);
  apply(parameters.trapezoidal);
  apply(parameters.s_curve);
  parameters.trapezoidal.max_deceleration_xy = limits[2];
  parameters.trapezoidal.max_deceleration_z = limits[3];
  parameters.s_curve.max_deceleration_xy = limits[2];
  parameters.s_curve.max_deceleration_z = limits[3];
  return parameters;
}
}  // namespace onboard_control
