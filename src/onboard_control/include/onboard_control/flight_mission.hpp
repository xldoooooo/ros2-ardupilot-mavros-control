/** @file flight_mission.hpp
 * @brief Own flight command identity, pending task, output mode and native takeoff evidence.
 * The node delivers events under its existing locks and remains responsible for ROS effects.
 */
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <string_view>

#include "onboard_control/command_identity.hpp"
#include "onboard_control/dob_controller.hpp"

namespace onboard_control
{
enum class ActiveTask {kNone, kTakeoff, kWaypoint, kLand};
enum class Hold {kNormal, kFailsafe};

// ControlStatus mode numbers are checked at the ROS boundary.
enum class FlightMode : std::uint8_t
{
  kIdle = 0, kTakeoff = 1, kMotion = 2, kHover = 3, kWaypoint = 4, kLand = 5, kFailsafeHold = 6
};

// Exact minimum climbs can acquire a small rounding error in the coordinate conversion.
inline constexpr double kTakeoffHeightEpsilonMeters = 1.0e-6;

/** A task, its last command and its output mode can have different lifetimes. */
template<typename Clock = std::chrono::steady_clock>
class FlightMission
{
public:
  using Time = typename Clock::time_point;
  struct Disarm
  {
    ActiveTask task;
    CommandIdentity command;
  };

  const CommandIdentity & command() const {return command_;}
  ActiveTask task() const {return task_;}
  FlightMode mode() const {return mode_;}
  std::uint8_t mode_code() const {return static_cast<std::uint8_t>(mode_);}
  bool engaged() const {return engaged_;}
  bool has_online_state() const {return control_ != Control::kUnknown;}
  bool external_control() const {return control_ == Control::kExternal;}
  bool fcu_landing() const {return control_ == Control::kLanding;}

  /** Yield once on an unexpected armed mode. A disconnected State cannot end
   * the pilot's sortie, even when its default value says armed=false. */
  bool observe_control_mode(bool connected, bool armed, std::string_view mode)
  {
    if (!connected) {return false;}
    if (!armed) {
      control_ = Control::kGuided;
      return false;
    }
    if (external_control()) {return false;}
    // Changing tickets must not erase an observed LAND or certify a new ticket's readback.
    if (mode == "LAND" && (fcu_landing() || task_ == ActiveTask::kLand)) {
      control_ = Control::kLanding;
      return false;
    }
    // An online armed GUIDED at process start permits explicit commands. Never infer
    // an earlier handover from a restart, or unlock an observed one on reconnect.
    if (mode == "GUIDED" && !fcu_landing()) {
      control_ = Control::kGuided;
      return false;
    }
    control_ = Control::kExternal;
    idle();
    return true;
  }

  /** A restarted client may reuse both its source and ticket. Keep the original grant. */
  bool matches(const CommandIdentity & reply) const
  {
    return task_ != ActiveTask::kNone && command_.source == reply.source &&
           command_.sequence == reply.sequence && command_.lease_generation == reply.lease_generation;
  }

  bool blocks_motion() const {return task_ == ActiveTask::kTakeoff || task_ == ActiveTask::kLand;}
  bool reports_cancellation() const
  {
    return task_ == ActiveTask::kTakeoff || task_ == ActiveTask::kWaypoint;
  }

  /** Native takeoff engages protection before PD+DOB starts issuing attitude commands. */
  bool uses_attitude_control() const
  {
    return mode_ == FlightMode::kMotion || mode_ == FlightMode::kHover ||
           mode_ == FlightMode::kWaypoint || mode_ == FlightMode::kFailsafeHold;
  }

  /** A new command starts a fresh evidence window, even before GUIDED is available. */
  void start_takeoff(const CommandIdentity & command, double altitude)
  {
    begin(command, ActiveTask::kTakeoff);
    requested_height_ = altitude;
    waiting_for_height_ = false;
    takeoff_accepted_ = false;
    discard_feedback();
    mode_ = FlightMode::kTakeoff;
    engaged_ = true;
  }

  /** Arming can change the Home and EKF height origins. Wait for both streams to advance. */
  void await_post_arm_height()
  {
    height_wait_started_ = Clock::now();
    waiting_for_height_ = true;
  }

  /** An armed readback does not mean the FCU has received the climb request. */
  bool awaiting_post_arm_height() const
  {
    return task_ == ActiveTask::kTakeoff && waiting_for_height_;
  }

  bool consume_post_arm_height(bool armed, Time pose, Time relative_altitude)
  {
    if (!waiting_for_height_ || !armed || pose <= height_wait_started_ ||
      relative_altitude <= height_wait_started_) {return false;}
    waiting_for_height_ = false;
    return true;
  }

  double requested_height() const {return requested_height_;}
  double target_local_z() const {return target_local_z_;}

  /** Freeze the measured start and resolved target at dispatch, before the FCU response. */
  double resolve_climb(double local_z, double start_z)
  {
    target_local_z_ = local_z;
    start_z_ = start_z;
    return target_local_z_ - start_z_;
  }

  void takeoff_accepted()
  {
    takeoff_accepted_ = true;
    started_ = Clock::now();
  }

  bool collecting_feedback(bool armed) const
  {
    return task_ == ActiveTask::kTakeoff && takeoff_accepted_ && armed;
  }

  void discard_feedback() {window_ = TakeoffWindow{};}
  void record_thrust(double thrust) {window_.add_thrust(elapsed(Clock::now()), thrust);}
  void record_velocity(Time when, double speed) {window_.add_velocity(elapsed(when), speed);}
  const TakeoffWindow & handover_window() const {return window_;}

  /** Apply the 10 cm handover allowance only above the actual minimum climb. */
  bool ready_for_hover(bool armed, bool pose_valid, double z, double minimum_rise) const
  {
    constexpr double allowance = 0.1;
    const double threshold = std::max(start_z_ + minimum_rise, target_local_z_ - allowance);
    return collecting_feedback(armed) && pose_valid && z + kTakeoffHeightEpsilonMeters >= threshold;
  }

  /** The command clock precedes route installation. Protection engages after generator creation. */
  void start_waypoints(const CommandIdentity & command) {begin(command, ActiveTask::kWaypoint);}
  void waypoints_prepared() {engaged_ = true;}
  void track_waypoints() {mode_ = FlightMode::kWaypoint;}
  // Both the speed gate and the final waypoint hold retain the selected controller.
  void hold_waypoint() {mode_ = FlightMode::kHover;}

  /** Only FCU observations following this request can confirm the new ticket. */
  void start_land(const CommandIdentity & command)
  {
    begin(command, ActiveTask::kLand);
    land_requested_ = started_;
    land_sent_ = land_observed_ = false;
    mode_ = FlightMode::kLand;
    engaged_ = false;
  }

  /** Delivery renews the confirmation timer. The task remains open until a later event. */
  void land_delivered()
  {
    started_ = Clock::now();
    land_sent_ = true;
  }

  /** Service delivery and a matching FCU mode sample are independent observations. */
  bool land_sent() const {return land_sent_;}
  bool land_observed() const {return land_observed_;}
  void observe_land_mode() {land_observed_ = true;}
  bool after_land_request(Time received) const {return received > land_requested_;}

  double elapsed(Time now) const {return std::chrono::duration<double>(now - started_).count();}
  bool timed_out(ActiveTask task, Time now, double timeout) const
  {
    return task_ == task && elapsed(now) > timeout;
  }

  void motion(const CommandIdentity & command)
  {
    command_ = command;
    mode_ = FlightMode::kMotion;
    engaged_ = true;
  }

  // Manual hover/cancel changes the ticket first. Gain selection still reads the outgoing mode.
  void manual_takeover(const CommandIdentity & command) {command_ = command;}
  void hover(Hold hold, bool armed)
  {
    mode_ = hold == Hold::kFailsafe ? FlightMode::kFailsafeHold : FlightMode::kHover;
    engaged_ = armed;
  }

  /** Disarm saves the result identity before route/observer cleanup and the idle transition. */
  Disarm begin_disarm()
  {
    Disarm completed{task_, command_};
    engaged_ = false;
    return completed;
  }

  // Retiring a task invalidates pending replies without replacing its result identity or mode.
  void retire() {task_ = ActiveTask::kNone;}
  void idle() {mode_ = FlightMode::kIdle; engaged_ = false;}

private:
  void begin(const CommandIdentity & command, ActiveTask task)
  {
    command_ = command;
    task_ = task;
    started_ = Clock::now();
  }

  CommandIdentity command_;
  ActiveTask task_{ActiveTask::kNone};
  FlightMode mode_{FlightMode::kIdle};
  bool engaged_{};
  enum class Control {kUnknown, kGuided, kLanding, kExternal};
  Control control_{Control::kUnknown};  // Independent of task cancellation, leases and reconnects.
  Time started_{}, height_wait_started_{};
  Time land_requested_{};  // Unlike the timeout clock, ACKs cannot renew the evidence boundary.
  bool land_sent_{}, land_observed_{};
  double requested_height_{}, start_z_{}, target_local_z_{};
  bool waiting_for_height_{}, takeoff_accepted_{};
  TakeoffWindow window_;
};
}  // namespace onboard_control
