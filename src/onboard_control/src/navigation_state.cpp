/** @file navigation_state.cpp
 * @brief Interpret driver observations and preserve the last accepted transform across gaps.
 */
#include "onboard_control/navigation_state.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <nlohmann/json.hpp>

namespace onboard_control
{
namespace
{
// Mode, map and driver session together identify the frame locked on arming.
std::string identity(const std::string & frame, const std::string & map, const std::string & session)
{
  return frame + "\n" + map + "\n" + session;
}
}  // namespace

/** A restarted process can see an armed FCU before Odin has reported any identity. */
void NavigationState::on_arm(bool airborne_start)
{
  if (airborne_start && !driver_seen_) {
    armed_identity_.reset();
    return;
  }
  armed_identity_ = identity(frame_, map_, session_);
}

void NavigationState::on_disarm()
{
  identity_changed_ = false;
  armed_identity_.reset();
  end_hold();
  fault_.clear();
}

/** Validate the entire driver sample before changing identity, fault latches or freshness. */
void NavigationState::observe_status(const std::string & data, Flight flight)
{
  const auto status = nlohmann::json::parse(data);
  const std::string mode = status.at("mode").get<std::string>();
  const std::string session = status.at("session_id").get<std::string>();
  const std::string map = status.at("map_path").get<std::string>();
  if ((mode != "odom" && mode != "map" && mode != "unsupported") || session.empty()) {
    throw std::invalid_argument("invalid Odin navigation identity");
  }
  const bool localized = status.at("localized").get<bool>();
  const bool connected = status.value("connected", true);
  const auto & tf_age = status.at("tf_age_seconds");
  if (!tf_age.is_number() && !tf_age.is_null()) {
    throw std::invalid_argument("invalid Odin TF age");
  }
  // Drivers can report null or a negative sentinel when no map transform is available.
  const auto age = tf_age.is_number() ? tf_age.get<double>() : -1.0;
  const auto incoming = identity(mode, map, session);
  if (!driver_seen_ && flight.armed && mode == "odom" && frame_ == mode && map_ == map) {
    // The first 2 Hz status may follow valid vision. No previous session has been replaced.
    armed_identity_ = incoming;
  } else if (!driver_seen_ && flight.armed && !armed_identity_) {
    // Returning to IDLE cannot reopen frame discovery after local control.
    armed_identity_ = (flight.command_seen || flight.has_task) ?
      identity(frame_, map_, session_) : incoming;
  }
  if (incoming != identity(frame_, map_, session_) && driver_seen_) {
    if (flight.armed || flight.airborne || flight.has_task) {
      identity_changed_ = true;
      fault_ = "Odin 工作模式、地图或设备会话在飞行任务中改变，请落地后重新连接";
    } else {
      identity_changed_ = false;
      fault_.clear();
      end_hold();
    }
    tf_valid_ = false;
  }
  if (armed_identity_ && *armed_identity_ != incoming) {
    identity_changed_ = true;
    fault_ = "飞行中禁止改变 Odin 工作模式、地图或设备会话";
  }
  frame_ = mode;
  map_ = map;
  session_ = session;
  localized_ = localized && connected;
  driver_tf_age_ = std::isfinite(age) && age >= 0.0 ? age : std::numeric_limits<double>::infinity();
  driver_seen_ = true;
  driver_connected_ = connected;
  driver_time_ = now_();
}

/** Only the driver's native odom<-map transform reaches this boundary. */
void NavigationState::observe_transform(
  NavigationTransform candidate, const Eigen::Vector3d & position,
  const Origin & local_origin, Flight flight)
{
  // Older drivers can publish map TF without reporting localization health.
  if (!driver_seen_) {frame_ = "map";}
  if (frame_ != "map") {return;}
  if (!candidate.normalize()) {
    tf_valid_ = false;
    return;
  }
  // An invalid/interrupted observation must not erase the airborne jump baseline.
  if (tf_valid_ || (flight.armed && tf_time_ != Time{})) {
    const Eigen::Vector3d odom_position = position - local_origin.value_or(Eigen::Vector3d::Zero());
    if (candidate.exceeds_jump_limits(
        odom_from_map_, odom_position, limits_.max_jump_m, limits_.max_jump_rad))
    {
      fault_ = "Odin 重定位修正跳变超过配置范围，请落地后重新确认定位";
      tf_valid_ = false;
      return;
    }
  }
  if (!flight.armed && !flight.has_task) {fault_.clear();}
  odom_from_map_ = candidate;
  tf_time_ = now_();
  tf_valid_ = true;
}

/** Publish a transform consistent with the accepted TF, origin and driver identity. */
void NavigationState::refresh_transform(const Origin & local_origin)
{
  task_to_local_ = NavigationTransform{};
  if (frame_ == "map" && tf_valid_ && local_origin && local_origin->allFinite()) {
    task_to_local_ = odom_from_map_;
    // b=T_FI is the existing local origin offset, not the current rotated physical lever arm.
    task_to_local_.translation += *local_origin;
  }
}

bool NavigationState::driver_ready(Time now, std::string & reason, bool allow_hold_recovery) const
{
  if (switch_pending_) {reason = "定位模式正在重启切换，等待机载服务重新连接"; return false;}
  if (!fault_.empty()) {reason = fault_; return false;}
  if (hold_started_ && !allow_hold_recovery) {
    reason = "定位保护已取消任务，等待定位恢复"; return false;
  }
  if (frame_ == "odom") {reason = "odom 本地任务坐标"; return true;}
  if (frame_ != "map") {reason = "当前 Odin 工作模式不支持飞行，请选择 odom 或重定位"; return false;}
  const auto age = [now](Time time) {return std::chrono::duration<double>(now - time).count();};
  if (!driver_seen_ || age(driver_time_) > limits_.status_timeout) {
    reason = "等待 Odin 重定位运行状态"; return false;
  }
  if (map_.empty() || !localized_) {reason = "Odin 地图尚未定位成功"; return false;}
  if (!tf_valid_ || age(tf_time_) > limits_.tf_timeout ||
    driver_tf_age_ + age(driver_time_) > limits_.tf_timeout)
  {
    reason = "Odin 地图定位关系无效或超时"; return false;
  }
  return true;
}

/** An armed map identity or a latched fault can outlive the current driver frame. */
bool NavigationState::needs_protection() const
{
  return frame_ != "odom" || hold_started_ ||
         (armed_identity_ && armed_identity_->rfind("odom\n", 0) != 0) || !fault_.empty();
}
}  // namespace onboard_control
