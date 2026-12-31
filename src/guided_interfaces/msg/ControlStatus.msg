# 机载端聚合发布的飞控、控制器、租约与诊断状态。
uint8 MODE_IDLE=0
uint8 MODE_TAKEOFF=1
uint8 MODE_MOTION=2
uint8 MODE_HOVER=3
uint8 MODE_WAYPOINT=4
uint8 MODE_LAND=5
uint8 MODE_FAILSAFE_HOLD=6

# 航点参考生成器、跟踪器与生成阶段的权威回读值。
uint8 REFERENCE_STEP_POSITION=0
uint8 REFERENCE_SECOND_ORDER_FILTER=1
uint8 REFERENCE_TRAPEZOIDAL_PROFILE=2
uint8 REFERENCE_JERK_LIMITED_S_CURVE=3
# 规划器带时间轨迹只用于实际回读，不能在请求中指定。
uint8 REFERENCE_PLANNER_TRAJECTORY=4
# 直线、巡线共用的路径跟随模式，沿程控速、横向纠偏。
uint8 REFERENCE_PATH_FOLLOW=5
uint8 TRACKING_POSITION_PD_DOB=0
uint8 TRACKING_TRAJECTORY_PD_DOB=1
uint8 REFERENCE_PHASE_IDLE=0
uint8 REFERENCE_PHASE_STEP=1
uint8 REFERENCE_PHASE_FILTERING=2
uint8 REFERENCE_PHASE_ACCELERATING=3
uint8 REFERENCE_PHASE_CRUISING=4
uint8 REFERENCE_PHASE_DECELERATING=5
uint8 REFERENCE_PHASE_COMPLETE=6

# 本次起飞锁定的策略和机载避障执行状态。
uint8 STRATEGY_STRAIGHT=0
uint8 STRATEGY_AVOID=1
uint8 STRATEGY_HOVER_ON_OBSTACLE=2
uint8 STRATEGY_LINE_FOLLOW=3
# 值 3 在旧私有接口中含义不明确，巡线必须双向确认本协议。
uint8 LINE_FOLLOW_PROTOCOL=1
uint8 AVOIDANCE_DISABLED=0
uint8 AVOIDANCE_WAITING=1
uint8 AVOIDANCE_EXECUTING=2
uint8 AVOIDANCE_BRAKING=3
uint8 AVOIDANCE_LAND=4

std_msgs/Header header
string interface_version
# Task coordinates are independent of MAVROS's historically named local "map" frame.
string navigation_frame
bool navigation_ready
string navigation_detail
string navigation_map
geometry_msgs/Transform task_to_local
geometry_msgs/Point task_position
geometry_msgs/Vector3 task_velocity
float64 task_yaw
bool fcu_connected
bool armed
# 新鲜落地证据和机载重启事务状态；用于 GUI 门控。
bool on_ground
bool reboot_in_progress
string autopilot_mode
bool local_position_valid
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64 roll
float64 pitch
float64 yaw
bool battery_valid
float64 battery_voltage
float64 battery_current
float64 battery_percentage
uint8 control_mode
string control_mode_label
bool controller_active
geometry_msgs/Point target_position
geometry_msgs/Vector3 target_velocity
geometry_msgs/Vector3 target_acceleration
float64 target_yaw
float64 target_yaw_rate
uint8 active_reference_generator
uint8 active_tracking_controller
uint8 reference_phase
uint8 flight_strategy
# 飞行前配置锁的权威回读，用于地面站重连恢复选择；不要以 active_reference 推断。
bool waypoint_configuration_locked
uint8 locked_reference_generator
uint8 locked_tracking_controller
bool avoidance_ready
uint8 avoidance_state
float64 avoidance_wait_remaining_seconds
string avoidance_detail
string lease_owner
bool lease_active
uint32 lease_remaining_ms
uint64 active_command_sequence
uint32 waypoint_index
uint32 waypoint_count
uint32 waypoint_arrival_failure_count
bool vehicle_abnormal
string vehicle_abnormal_reason
bool message_rates_configured
bool thrust_mode_verified
float64 hover_throttle
bool setpoint_conflict
string failsafe_reason
string status_message
float64 control_rate_hz
float64 max_jitter_ms
uint64 deadline_miss_count

# 当前自动校准阶段；索引仍指向该点，融合确认后才推进。
bool calibration_active
string calibration_job_id
string calibration_detail

# 与视觉模块在线状态分开声明机载能力。未选时详情为空。
uint8 line_follow_protocol
string line_follow_detail

# 自动寻码能力及当前航段状态。正偏移指向原入点航段前方。
uint8 TAG_SEARCH_PROTOCOL=1
uint8 tag_search_protocol
int32 tag_search_id -1
bool tag_search_seen
string tag_search_phase
float64 tag_search_offset_m
float64 tag_search_limit_m
string tag_search_detail

# 飞行自检取机载同一帧证据。无有效样本时年龄为 -1，无可用高度或悬停参数时为 NaN。
float64 pose_age_seconds
float64 velocity_age_seconds
float64 pose_timeout_seconds
bool home_altitude_received
bool origin_confirmed
bool origin_pending
float64 origin_height_tolerance_m
float64 external_z
bool height_ready
# 飞控参数原值，GUID_OPTIONS 未收到时为 -1。
int64 guid_options
float64 mot_thst_hover
# 当前任务坐标系内允许的起飞目标区间。
float64 minimum_takeoff_z
float64 maximum_takeoff_z

# 与 lease_owner 一起标识客户端实例和本次连续持权，未持权时只认 lease_active。
uint64 lease_client_instance
uint64 lease_generation
# 当前任务按受理时的来源、持权代次和 active_command_sequence 标识，交接后仍属于原提交者。
string active_command_source_id
uint64 active_command_lease_generation
# 产生 lease_generation 的实际申请或断期恢复心跳序号。续租和拒绝不改变，无持有者时为 0。
uint64 lease_grant_sequence

# 运动保护的起飞锁定值与实时状态分开回读，仅监测时不干预控制。
uint8 MOTION_GUARD_MONITOR=0
uint8 MOTION_GUARD_OFF=1
uint8 MOTION_GUARD_ENFORCE=2
uint8 locked_motion_guard
uint8 GUARD_IDLE=0
uint8 GUARD_NORMAL=1
uint8 GUARD_SUSPECT=2
uint8 GUARD_BRAKING=3
uint8 GUARD_RECOVERING=4
uint8 motion_guard_state
string motion_guard_detail
