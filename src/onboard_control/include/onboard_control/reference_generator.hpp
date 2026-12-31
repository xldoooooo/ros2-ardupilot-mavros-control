/**
 * @file reference_generator.hpp
 * @brief 航点参考生成器、统一偏航限速与独立平移参数组。
 */
#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include <Eigen/Core>

#include "onboard_control/dob_controller.hpp"

namespace onboard_control
{

/** 与 ExecuteWaypoints.srv 数值保持一致的命令生成方法。 */
enum class ReferenceGeneratorType : std::uint8_t
{
  kStepPosition = 0,
  kSecondOrderFilter = 1,
  kTrapezoidalProfile = 2,
  kJerkLimitedSCurve = 3,
  kPathFollow = 5,  // 4 仅用于回读原生避障规划器。
};

/** 与 ExecuteWaypoints.srv 数值保持一致的跟踪控制方式。 */
enum class TrackingControllerType : std::uint8_t
{
  kPositionPdDob = 0,
  kTrajectoryPdDob = 1,
};

/** 起飞锁的一部分。零值对应只记录，不改变控制输出。 */
enum class MotionGuardMode : std::uint8_t {kMonitor = 0, kOff = 1, kEnforce = 2};

/** 参考生成器当前阶段，用于状态回读与实验数据解释。 */
enum class ReferencePhase : std::uint8_t
{
  kIdle = 0,
  kStep = 1,
  kFiltering = 2,
  kAccelerating = 3,
  kCruising = 4,
  kDecelerating = 5,
  kComplete = 6,
};

/** 二阶滤波参数；直线限额继承公共组，避障限额继承原生规划器。 */
struct SecondOrderFilterParameters
{
  double wn_xy{0.8};
  double zeta_xy{1.1};
  double wn_z{0.6};
  double zeta_z{1.1};
  double max_velocity_xy{0.30};
  double max_velocity_z{0.15};
  double max_acceleration_xy{0.18};
  double max_acceleration_z{0.10};
  double completion_position_tolerance{0.005};
  double completion_velocity_tolerance{0.01};
  // 低速寻码遇到速度饱和时，前馈使用实际参考速度差，避免沿用未限幅的加速度。
  bool use_limited_acceleration{false};
};

/** 普通梯形速度参数；加速和减速上限分开，便于公平实验。 */
struct TrapezoidalProfileParameters
{
  double max_velocity_xy{0.30};
  double max_velocity_z{0.15};
  double max_acceleration_xy{0.18};
  double max_acceleration_z{0.10};
  double max_deceleration_xy{0.20};
  double max_deceleration_z{0.12};
};

/** 七阶段限 jerk S 曲线参数；长航段会自动形成恒速平台。 */
struct JerkLimitedSCurveParameters
{
  double max_velocity_xy{0.30};
  double max_velocity_z{0.15};
  double max_acceleration_xy{0.18};
  double max_acceleration_z{0.10};
  double max_deceleration_xy{0.20};
  double max_deceleration_z{0.12};
  double max_jerk_xy{0.15};
  double max_jerk_z{0.08};
};

/** 参考方法配置集合；各方法保留形状参数，运动限额按飞行策略选择。 */
struct ReferenceGeneratorParameters
{
  double max_yaw_rate{1.0};  // 所有参考方法共用的偏航角速率上限，rad/s。
  SecondOrderFilterParameters second_order;
  TrapezoidalProfileParameters trapezoidal;
  JerkLimitedSCurveParameters s_curve;
};

/** 一次 100 Hz 更新产生的完整轨迹参考与阶段状态。 */
struct GeneratedReference
{
  ControlReference control;
  double yaw_rate{0.0};
  ReferencePhase phase{ReferencePhase::kIdle};
  bool finished{false};
};

/** 一次最短路径偏航更新；finished 仅表示参考角已到达目标。 */
struct YawReference
{
  double yaw{0.0};
  double yaw_rate{0.0};
  bool finished{true};
};

/** 保留正负半周两个边界，供运动意图、航点与校准共用。 */
double normalize_angle(double angle);

/** 按实际周期限制偏航角增量；不限制角加速度。 */
YawReference limit_yaw_reference(
  double previous_yaw, double target_yaw, double dt_seconds, double max_yaw_rate);

class NavigationReferenceJoin;

// 近点收尾范围由引导和运动保护共用，避免把悬停时厘米级的修正当作巡航。
inline constexpr double kCaptureDistance = .03;  // m
inline constexpr double kCaptureSpeed = .05;  // m/s

/** 航段内每拍输入；测量与航段起点都已扣除循线伺服的偏移。 */
struct GuidanceInput
{
  double dt;
  VehicleKinematics measured{};
  std::optional<double> stationary_seconds{};  // 原始定位连续不变时长，缺流时无值。
  std::optional<double> position_error{};  // 同一局部坐标系中外部位置和飞控的水平距离，m。
  std::optional<Eigen::Vector2d> external_velocity{};  // 经坐标修正的外部水平速度，m/s。
  bool velocity_consistent{};  // 原始位移已与同一窗口的速度积分核对。
  bool local_progressing{true};  // 飞控消息的源时间戳是否在推进。
  double evidence_age{};  // 最老的有效观测距今的秒数，等待新帧不算稳定时间。
  bool pause{false};  // 制导执行器传入，算法只负责生成减速曲线。

  std::optional<double> velocity_error() const
  {
    if (!external_velocity) {return std::nullopt;}
    return (*external_velocity - measured.velocity.head<2>()).norm();
  }
};

/** 航点制导接口。算法决定将地图修正作用于生成的参考还是空间目标。 */
class WaypointGuidance
{
public:
  virtual ~WaypointGuidance() = default;

  /** 从静止参考状态建立一个航段；所有方法沿同一条空间直线同步三轴。 */
  virtual void reset(
    const Eigen::Vector3d & start_position,
    double start_yaw,
    const Eigen::Vector3d & target_position,
    double target_yaw) = 0;

  virtual GeneratedReference sample() const = 0;
  virtual GeneratedReference advance(const GuidanceInput & input, NavigationReferenceJoin & join) = 0;
};

/** 按时间推进的轨迹仍可独立用于寻码与受检直线。 */
class ReferenceGenerator : public WaypointGuidance
{
public:
  GeneratedReference advance(const GuidanceInput & input, NavigationReferenceJoin & join) final;

  /** 按实测控制周期推进并返回位置、速度、加速度和偏航参考。 */
  virtual GeneratedReference update(double dt_seconds) = 0;

  /** 缩短当前直线至可停位置，不重新起步；已进入制动段时保持原规划。 */
  virtual void request_stop() = 0;
};

/** 将水平、垂直分量限制投影到三维单位切向。 */
double path_limit(const Eigen::Vector3d & direction, double maximum_xy, double maximum_z);

/** 所有航点算法的构造入口；扩展算法不需要更改任务或到点状态机。 */
std::unique_ptr<WaypointGuidance> make_waypoint_guidance(
  ReferenceGeneratorType type, const ReferenceGeneratorParameters & parameters);

/** 校验独立参数组；失败时由调用者拒绝启动节点。 */
bool valid_reference_generator_parameters(
  const ReferenceGeneratorParameters & parameters) noexcept;

/** 按任务选择创建唯一活动生成器；构造只发生在航点任务边界。 */
std::unique_ptr<ReferenceGenerator> make_reference_generator(
  ReferenceGeneratorType type,
  const ReferenceGeneratorParameters & parameters);

}  // namespace onboard_control
