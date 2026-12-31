/**
 * @file dob_controller.hpp
 * @brief Three-axis PD+DOB with selectable acceleration-output slew limits.
 */
#pragma once

#include <deque>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace onboard_control
{

/** 控制增益、飞行器推力映射和输出安全限幅。 */
struct ControllerParameters
{
  double wn_xy{2.236};
  double zeta_xy{0.8};
  double wn_z{2.236};
  double zeta_z{0.6};
  double observer_xy{1.5};
  double observer_z{0.6};
  double hover_throttle{0.39};
  double thrust_ratio{2.5};
  double gravity{9.8};
  double max_acceleration_xy{4.0};
  double max_acceleration_z{4.0};
  double max_jerk_xy{0.0};  // Horizontal output slew in m/s^3; zero disables it.
  double max_jerk_z{0.0};  // Vertical output slew in m/s^3; zero disables it.
  double max_disturbance{3.0};
  double max_tilt_rad{0.4363323129985824};  // 25 degrees.
  double min_total_acceleration_z{2.0};
};

/** 启动和运行中切换共用的六项增益约束，观测器增益允许为零。 */
bool valid_gain_profile(const ControllerParameters & profile) noexcept;

/** 控制器所需的最新本地 ENU 运动状态。 */
struct VehicleKinematics
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
};

/** 仅在速度控制的航段内生效，停车保持时交还三轴位置控制。 */
struct AlongTrackControl
{
  Eigen::Vector2d tangent{Eigen::Vector2d::Zero()};  // 水平单位切向，零向量表示位置控制。
  double forward_limit{};  // DOB 补偿之后允许的最大正向加速度，m/s²。
  std::optional<double> braking{};  // 位置不可信时仅退出已有的沿程速度，避免错误反馈持续施力。
  bool velocity_only{true};  // 轨迹跟踪仅限速时仍保留位置反馈。
  bool active() const {return !tangent.isZero(0.);}
};

/** 由运动意图、悬停或航点执行器生成的统一参考。 */
struct ControlReference
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
  double yaw{0.0};
  AlongTrackControl along_track{};
};

/** 一次控制计算产生的姿态、油门与诊断量。 */
struct ControlOutput
{
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
  double thrust{0.0};
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
  Eigen::Vector3d disturbance{Eigen::Vector3d::Zero()};
  // Diagnostic mapping result before thrust clipping; excludes gravity.
  Eigen::Vector3d mapped_acceleration{Eigen::Vector3d::Zero()};
  bool valid{false};
};

/** 只收集本次原生起飞的推力与垂速，时间均为同一单调时钟的秒数。 */
class TakeoffWindow
{
public:
  // 最多容忍三帧 50 Hz 推力回读间隔。
  static constexpr double kMaxGap = 0.06;
  void add_thrust(double time, double thrust);
  void add_velocity(double time, double velocity);

  struct Estimate
  {
    double input_z;
    double disturbance_z;
    double half_spread_z;  // 前后半窗估计差的一半，用于限制首拍配平修正。
  };
  std::optional<Estimate> estimate(double now, const ControllerParameters & parameters) const;

private:
  struct Sample
  {
    double time;
    double velocity;
    double thrust;
  };
  std::deque<Sample> samples_;
  double filter_start_{-1.0};
  double last_time_{-1.0};
  double last_thrust_{0.0};
  double filtered_{0.0};
};

/** 唯一生产 PD+DOB 实现；所有持续控制模式均调用该类。 */
class DobController
{
public:
  explicit DobController(const ControllerParameters & parameters);

  /** Clear observer history when releasing control or making a discontinuous control transition. */
  void reset();

  /** 仅原生起飞转悬停时调用；窗口无效时沿用原始初始化。 */
  bool start_takeoff_handover(const TakeoffWindow & window, double now);

  /** Rotate observer and acceleration history when the horizontal world axes change. */
  void rotate_horizontal_frame(double yaw_delta) noexcept;

  /** Preserve disturbance/output when switching the horizontal velocity measurement source. */
  void rebase_horizontal_velocity(const Eigen::Vector2d & velocity) noexcept;

  /** 用飞控已标定的 MOT_THST_HOVER 更新推力映射；非法值不会生效。 */
  bool set_hover_throttle(double hover_throttle) noexcept;

  /** Switch gains, retaining output slew history; optionally preserve the disturbance estimate. */
  bool set_gain_profile(const ControllerParameters & profile,
    const Eigen::Vector3d * preserve_velocity = nullptr) noexcept;

  /** 返回当前实际用于推力映射的悬停油门。 */
  double hover_throttle() const noexcept {return parameters_.hover_throttle;}

  /** Compute attitude/thrust, optionally limiting the complete acceleration output slew. */
  ControlOutput compute(
    const VehicleKinematics & state,
    const ControlReference & reference,
    double dt_seconds,
    bool use_acceleration_feedforward = false,
    bool use_output_jerk = false);

  const Eigen::Vector3d & disturbance() const noexcept {return disturbance_;}

private:
  ControllerParameters parameters_;
  Eigen::Vector3d observer_state_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d disturbance_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d previous_input_{Eigen::Vector3d::Zero()};
  struct Handover
  {
    TakeoffWindow::Estimate estimate;
    double elapsed{0.0};
    double correction{0.0};
  };
  std::optional<Handover> handover_;
};

}  // namespace onboard_control
