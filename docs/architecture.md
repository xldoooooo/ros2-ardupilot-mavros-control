<!-- 项目运行架构、数据流、服务边界与开发修改入口。 -->
# 项目架构

RotorStack 是基于 ROS 2 和 ArduPilot 的旋翼无人机软件平台。地面站接收人工操作和上位机任务，机载控制器执行航点与轨迹跟踪，ArduPilot 完成底层飞控。实机与 SITL 复用机载控制器及高层协议。自动巡检是其中一种应用，按需调用定位、避障、AprilTag 修正和媒体服务。

## 框架结构

![项目框架结构示意图](images/architecture.png)

图中箭头表示主要业务或数据流；同一框内可能包含多个进程。ROS 2/DDS 是分布式通信机制，项目没有单独的中央 ROS 消息服务器。图中省略参数服务、诊断和部分状态回传，具体接口见下表。

## 模块职责与代码位置

| 层次 / 模块 | 主要职责 | 实现入口 |
| --- | --- | --- |
| 地面站 | PySide6 界面、航点编辑、连接与租约、状态显示；ROS 客户端发送高层意图 | [ground_station.py](../ground_station.py)、[qt_ui/](../ground_station_core/qt_ui/)、[ros_controller.py](../ground_station_core/ros_controller.py) |
| 上位机接入 | WebSocket 协议、命令映射、航线适配、巡检编排及结果回传；运行在地面站内 | [upstream/](../ground_station_core/upstream/)、[route_profiles/](../config/ground/route_profiles/) |
| 机载控制器 | 控制权、任务状态机、导航坐标转换、参考生成、PD+DOB 跟踪、故障处理与自动校准编排 | [onboard_control/src/](../src/onboard_control/src/) |
| MAVROS / ArduPilot | MAVROS 转换 ROS 与 MAVLink；ArduPilot 负责 EKF、姿态等底层控制与执行器输出 | [MAVROS 配置](../config/mavros/)、[启动组件](../scripts/onboard/components/)；MAVROS 与 ArduPilot 为外部依赖 |
| Odin 驱动 | 接入设备定位与点云，在发布层处理固定安装外参，输出 FCU 中心里程计和降采样点云 | [drivers/odin/](../drivers/odin/) |
| extnav 桥 | 接收原始 Odin 里程计，应用水平修正及原点约定，向 MAVROS 提供外部导航观测 | [extnav_patch/](../correction_service/extnav_patch/)；生产包为 `extnav_bridge` |
| 避障桥与 CPU 规划器 | 桥适配目标身份、坐标和规划结果；独立 CPU 工程负责地图、搜索、重规划和轨迹计算 | [avoidance_bridge/](../src/avoidance_bridge/)；外部工作区由 `AVOIDANCE_WORKSPACE` 指定 |
| 可选 FPGA 后端 | 复用规划协议，以 CPU A* 与 FPGA Ising/QUBO 后端生成候选及可执行轨迹 | [fpga_avoidance/](../fpga_avoidance/)；独立源码、Python 环境和构建产物 |
| AprilTag 修正 | 下视图像与原始 Odin 数据配对、Tag 位姿估计、多 Tag 滑窗求解及修正事务 | [correction_service/](../correction_service/)、[correction_native/](../src/correction_native/) |
| 机载视频 | 相机采集、推流、本地缓存、抓拍及上传队列；消费机载任务事件 | [onboard_video_node.py](../video_service/onboard_video_node.py)、[camera_service.py](../video_service/camera_service.py)、[onboard_media.py](../video_service/onboard_media.py) |
| 地面媒体 | 接收原始流、去畸变、直播与录像、媒体索引及文件交付；独立于 GUI | [ground_media.py](../video_service/ground_media.py)、[ground_relay.py](../video_service/ground_relay.py)、[media_store.py](../video_service/media_store.py) |
| SITL 与预览 | 私有进程内启动飞控、MAVROS、机载控制、定位及可选规划。宿主读取本轮快照，保留独立机体模型与 TF | [会话](../visual_simulation/session.py)、[隔离栈](../visual_simulation/sitl/stack.py)、[guided_sim/](../src/guided_sim/) |

## 主要数据流

### 飞行任务与控制闭环

1. 人工操作或上位机命令进入地面站。上位机航线可先经 `route_adapter.py` 生成执行副本，保留业务点号与照片编号映射。
2. `GroundStationRosController` 申请控制租约、发送心跳，并通过共享服务提交飞行指令或航点任务。
3. `onboard_control` 检查权威状态，管理任务进度，将任务坐标转换到 FCU 本地坐标，生成位置、速度、加速度参考。
4. 轨迹跟踪器根据参考及反馈计算姿态和归一化推力，经 `/mavros/setpoint_raw/attitude` 发送给 MAVROS，再由 MAVLink 进入 ArduPilot。起飞、降落等离散操作还使用对应 MAVROS 服务。
5. FCU 遥测经 MAVROS 返回机载控制器；`ControlStatus`、`CommandResult` 等再供地面站显示和上位机结果编排使用。

**地面站不承担固定周期飞行控制；规划器也不直接输出飞控 setpoint。** 机载控制器是项目姿态 setpoint 的唯一输出源，ArduPilot 仍承担底层控制。租约、任务状态和故障处理均由机载权威执行，GUI 状态只是投影。

地面租约决定哪一张命令票可以提交，飞控回读决定程序能否控制。两者分别归 `FlightAuthority` 和 `FlightMission` 所有。后者收到飞控在线的 `State` 时识别[外部接管](README-manual.md#外部接管)，不依赖任务票、地图或网络时钟。退出任务时撤销待处理动作，飞控离线时的默认未武装值不能结束接管。进程启动后须先获得在线状态才能执行飞行命令。允许预先排队的原点初始化仍须在写入前复核持权、落地和高度证据。

地图保护只处理本进程已接手的控制或任务。若启动时已武装且尚无 Odin 身份，`NavigationState` 在未接手控制时以首份有效状态建立基准，不能用默认 odom 代替已知会话。已开始的本地悬停也受原坐标系保护。

### 航点制导

[WaypointSegment](../src/onboard_control/include/onboard_control/waypoint_segment.hpp) 持有当前航段唯一的 [WaypointGuidance](../src/onboard_control/include/onboard_control/reference_generator.hpp)。时间轨迹先采样，再叠加地图修正。路径跟随先平滑修正终点，再从实测位置计算剩余距离，时间步长仅用于限制参考变化和检测停滞。两者共用偏航限速、巡线修正、到点判定和末点保持。Tag 短程寻码仍使用独立的低速平滑轨迹。

[路径跟随](../src/onboard_control/src/path_following.cpp) 复用所选机型的 `straight_max_*` 限额及 `s_curve_max_deceleration_*`、`s_curve_max_jerk_*`。平缓段沿水平投影测距，陡坡按高度测距。水平航程超过 3 cm 时，[控制器](../src/onboard_control/src/dob_controller.cpp) 去除水平切向位置反馈，并在扰动补偿和输出变化率限制后约束正向指令。高度环保留配平能力。近竖直段保持水平位置，低速收尾交还完整位置控制。

[MotionGuard](../src/onboard_control/src/motion_guard.cpp) 只处理普通直线与巡线的水平航段。[OdinHealth](../src/onboard_control/src/odin_health.cpp) 提供原始 XY 重复时长、同坐标系的位置差和可用的外部速度。飞控位置与外部位置先在 FCU local 比较，循线进度另扣掉上一拍视觉偏移。航段管理器在采样前判定、采样后施加约束，控制器在 DOB 和输出变化率限制后执行。航段切换清空状态。避障、寻码、校准、手动和末点悬停不走这一分支。

- `motion_guard` 缺省 0 仅监测，1 关闭，2 正式启用。关闭和仅监测的控制输出相同。路径跟随三档均保留自身限速和停滞制动，使用同一判定消除瞬时偏差误停。查看 `TrackingSample.along_track_braking` 可区分实际制动和监测提示。
- 正式启用时，定时参考沿程超前接近 0.80 m 暂停时钟，回落到 0.64 m 后继续。超过该算法巡航速度 0.15 m/s 持续 0.10 s，或运动中原始 XY 持续重复 0.10 s 且有明显速度时，限制继续加速。
- 位置阶跃没有轨迹时钟。正式启用时保持目标位置，沿程前推从第一拍起使用 S 曲线的水平加速度限额。在接近巡航速度的最后 0.15 m/s 内将正向指令上限线性降至零，避免反复全力加速再滑行。两项参数默认继承直线限额。停滞检查按该加速度从零累算可达速度，不要求起步就达到巡航速度。
- 持续 0.5 s 的位置偏差超过 0.30 m、运动时重复定位且有停滞或速度等证据、沿程推进不足均可进入制动。将实测净位移和同一窗口内逐拍累加的参考行程比较，进展不足 10% 时检查停滞。位置相符且实测后退时允许顶风纠偏。若两路速度均显示后退但数值暂时不符，还要用原始位移核对速度积分。单帧异常、静止悬停或缺少可选辅助话题不单独触发。
- 同一窗口内先退再进可能让净位移接近零。飞控沿程速度在 ±0.05 m/s 内时，若方向暂时不符，须有位置和外部速度积分同时证实后退、两路速度差在容许范围内，才从实测后退位置重新检查进度。窗口切换后清空，不累加抖动路程。
- 制动时保留横向位置和高度控制，冻结高度参考，消减已有沿程速度。路径跟随暂停地图修正和偏航更新，避免改变制动方向。正式启用且原始位置恢复更新后，辅助速度可减轻接近静止时的反推。原始位移通过速度积分校验后才允许补充阻尼，额外制动的速度变化量不超过触发前的沿程参考速率。
- 恢复时检查曾参与判定的数据源是否持续更新，位置差低于 0.24 m，稳定 0.5 s。有速度对照时，速度差须不超过 0.24 m/s，且该窗口的飞控沿程位移与外部速度积分之差不超过 0.12 m，避免在估计器仍修正位置时放行。单纯无进展还需重新看到可信位移，仅有飞控时按实测进展放行。
- 路径跟随从实测投影继续。正式启用的轨迹跟踪若相对剩余航段仍有超过 0.05 m/s 的反向余速，先暂停轨迹时钟，按该方法的水平加速度限额进行沿程速度控制。余速消除后从当前水平位置重新起步，不补走暂停时间。

巡线若因原始定位不连续失去已确认的基准，仍然触发保护中止。已进入沿程制动时，[巡线执行器](../src/onboard_control/src/line_execution.cpp) 锁住保护原因，停止采用图像，待沿程制动保护解除后才把当前位置交给悬停并回报任务失败。期间不再推进航点。

控制诊断日志在状态切换时记录 `[MOTION_GUARD]`。按任务序号和航点查看原始 XY 重复时长、位置差、速度差及实际制动标志，负数表示对应观测缺失。

这项保护无法识别所有带偏差的移动定位，也不保证真实速度或停车距离。横向、竖直方向仍依赖定位反馈。原有定位失效、遥测中断和控制权保护继续独立运行。

扩展算法时实现 `reset`、`sample` 和 `advance`，在 `make_waypoint_guidance` 注册并同步更新航点准入、协议常量、地面模式和仿真校验。新增算法直接输出统一参考，任务执行器继续负责状态切换、控制权和保护。

### 通知与控制时序

姿态 setpoint 和飞控请求保持直接发送。机载端在状态转换处组装完整消息，[通知队列](../src/onboard_control/include/onboard_control/flight_output_queue.hpp)的三个工作线程只负责发布。回执、媒体事件、展示各自按序。回执最多 512 条，给终态留 32 个位置，其中 8 个仅供降落终态。抓拍最多 256 条。达到上限时不挤掉已受理的单次事件，拒收和发送错误在状态中累计告警。录像开关和展示更新可合并或替换。

正常交接时，同一条未完成的依赖链共用一个短等待，最长为控制周期的三分之一且不超过 3 ms。不同已完成交接耗时可累加。定时路径刷新只在三个队列均空闲时进入。抓拍仅等先前刷新的剩余交接时间，不等要排在自己后面的清路消息。正常顺序为旧刷新、抓拍、清路、回执。旧刷新超时后，抓拍可以先发，旧刷新仍可能插在抓拍和清路之间。

媒体积压达到 1 s 或降落回执进入时，解除对已有抓拍的等待并报告，抓拍仍按原身份送出。展示拥塞也可使结果先于路径清空到达。接收端须按原票核对，不能据不同话题的收到顺序认定照片已生成。退出时先关准入、释放飞行锁再排空，若中间件永久不返回仍需进程监管。

### 定位与 AprilTag 修正

Odin 设备经项目驱动输出 `/odin1/odometry_highfreq`，其 pose 为 `odom ← fcu`，参考点在 FCU 中心，twist 在 FCU 机体系。固定安装角和杆臂只在驱动中补偿，下游不重复处理。

`extnav_bridge` 将 raw 里程计转换为最终外部导航观测，发布 `/mavros/vision_pose/pose`；ArduPilot EKF 融合后，再通过 MAVROS 返回本地位姿和速度。raw Odin、extnav 输出与 FCU 融合输出是三个不同阶段的数据。

有下视相机时，`correction_native` 负责原生接收、采集及视觉热路径，Python `correction_service` 负责采样任务、滑窗、候选和事务。它使用**未经 Tag 修正的 raw Odin**与图像配对，结合相机标定及已知 Tag 位置求水平 `x/y/yaw` 修正，经 `SetCorrection` 写入 extnav；session/revision 用于核对修正身份。该模块不修正世界高度。[下视共享](downcam-sharing.md)只在机内分发选中的采集帧。预检向机载控制器回报当前 ID 的可见性和原始采集时间。

手动校准来自独立面板；航点自动校准由 `waypoint_calibration.cpp` 编排：到点后申请校准写权限，按本次航线开关决定是否先观察和寻码，正式采样并应用，再等待 FCU 融合一致后推进航点。修正服务 ACK 与 FCU 已融合是两种不同状态。坐标细节见 [odom/map](odom-map.md)，业务限制见 [Tag 工作流](tag-waypoint-workflow.md)。

### 避障规划与轨迹执行

机载控制器将业务目标送给 `avoidance_bridge`。桥把 FCU 状态和目标转换到规划坐标，交给原生规划器，并将结果中的轨迹段转换回控制坐标。桥自身不建图、不搜索，也不按自己的周期替规划器重规划。

默认 CPU 规划器位于仓库外的独立 `dyn_small_obs_avoidance-ros2` 工作区，读取 Odin 降采样点云及桥适配后的里程计，负责地图与搜索。控制器消费多项式轨迹及其限额，负责实际跟踪和航点到达判定。只有遇障悬停和自主避障要求避障就绪。直线和[巡线](line-follow.md)复用直线参考与跟踪器。巡线进程只提出独立的 raw 几何，控制器复核后按当前变换增补横向参考。

FPGA 模块是可移除的另一后端，内部仍包含 CPU 处理，真实求解来源可能为直接路径、CPU 回退或 FPGA 参与。管理器经 `/avoidance/backend/select` 启动并检查后端，再切换桥的规划命名空间；默认启动 CPU。FPGA 不替代机载控制器，也不直接连接飞控执行链。详见 [避障桥](../src/avoidance_bridge/README.md)和 [FPGA 模块](../fpga_avoidance/README.md)。

### 视频与巡检媒体交付

机载控制器发布会话与航点抓拍事件，独立视频节点消费事件并控制采集。FFmpeg 单次占用相机，机载保存原片并向地面推送原始 RTSP；照片正常上传，完整原片按地面请求补传。上传队列通过 rsync/SSH 传输，地面核验并确认入库。

地面媒体服务对原始流处理一次，同一编码结果用于去畸变直播和录像，并维护媒体索引、HTTP 浏览/下载及 FTP 文件交付。可选公网 RTSP 转推复制已有编码流，远程 FTP 发布交付文件。地面站读取媒体状态和路径后，再按上位机协议回传巡检结果。

视频数据不经 ROS 传输；ROS 承载视频控制、状态和事件。关闭 GUI 或预览窗口不会停止独立媒体后台。媒体处理失败与飞行任务状态分别管理，详见 [视频服务](../video_service/README.md)。

## 接口与进程边界

| 边界 | 协议 / 核心接口 | 内容 |
| --- | --- | --- |
| 上位机 ↔ 地面站 | WebSocket；[协议说明](websocket/上位机-WebSocket%20对接.md) | 高层业务命令、状态和巡检回执 |
| 地面站 ↔ 机载控制器 | ROS 2；[guided_interfaces](../src/guided_interfaces/) 飞行接口 3.12 | `AcquireControl`、`FlightCommand`、`ExecuteWaypoints`、`ControlHeartbeat`、`ControlStatus` |
| 控制器 ↔ 避障桥 | ROS 2；`AvoidanceRequest` / `AvoidanceResult` | 带任务身份的请求、轨迹段、规划状态与运动限额 |
| 避障桥 ↔ 规划后端 | 外部 `path_planning` 接口 | `SetGoal`、`PlanMotion`、`PlanResult`；CPU / FPGA 使用不同命名空间 |
| 修正调用方 ↔ 修正服务 ↔ extnav | ROS 2；[correction_interfaces](../src/correction_interfaces/) 2.0 | 资源所有权、采样/清窗/停止、候选应用、修正及最终样本身份 |
| 控制器 / 视频面板 ↔ 视频节点 | ROS 2；独立视频接口 3.3 | `SetVideoState`、`VideoControl`、`VideoCapture`、`VideoStatus`、抓拍回执 |
| MAVROS ↔ FCU | MAVLink；实机串口、SITL 网络连接 | 遥测、参数、离散命令、外部导航观测及控制输出 |
| FPGA 进程 ↔ 板卡 | UDP | 板卡身份、求解请求和结果；不传飞行控制命令 |
| 飞机 ↔ 地面媒体 ↔ 外部客户端 | RTSP、HTTP、rsync/SSH、FTP | 视频流、媒体文件、事件通知、入库确认和交付路径 |

飞行接口 3.12 将运动保护加入飞行配置、状态和控制采样。路径跟随使用 `reference_generator=5` 和 `tracking_controller=1`。仅直线和巡线支持，起飞时锁定，航点上传时复核。已有轨迹配置和默认值保持不变。

飞行接口按一次连续持权识别命令。地面客户端启动时生成非零 `client_instance`，同名重启可从自己的第一张票开始。首次申请用 `lease_generation=0`，机载端在授权响应和状态中给出非零代次。`ControlStatus` 的来源名、实例号、版本和有效持权状态均匹配后，地面端才可发送命令。

- 连续续租保留代次。释放后再申请、过期后重新授权或用有效心跳恢复均换代。机载进程启动时随机化代次起点。心跳和主动释放须指向原代次。
- `ControlStatus.lease_grant_sequence` 是真正产生当前代次的申请序号或断期恢复心跳序号。普通续租、被拒请求不改变它。未持权时先看 `lease_active`。地面端只在本实例内按已发序号判定新旧，代次仅用于相等比较。撤销发出后，迟到的旧状态既不能授权新命令，也不能让心跳切回已撤销的代次。
- 首笔申请未获确认时，重试使用新序号，`cancel_acquire_sequence` 指向首笔。退出时若上次确认的授权和当前在途申请都有可能持权，同时携带原代次和该轮首笔。机载端只释放同一客户端中匹配任一候选的授权。撤单先到时仅拦截该轮申请，不推进其他心跳的序号。仅拦截、未实际释放时服务返回 `granted=false`。
- 退出未获确认后重新启用，若新申请遭拒，再退出时须重试原撤销并等回执。释放时服务不可用，即使控制已经停用，再次退出也须重试。
- 运动、飞行、航点、导航和原点请求携带原持权代次。地面端从确认和入队开始绑定，等待 Tag 核验期间也不换代。机载端先核对代次，再消耗飞行序号。可靠回执按原票、来源、命令和代次归并，旧任务终态仍可返回原票。
- ground_station 的 `FlightSequence` 在准入时保存不可变的 `WaypointSession`，每次自动起飞、提交航点、降落或清除异常前核对原客户端、连接和持权期。旧回执仍反馈给原站。切换显示站不改变已接任务的来源。若要在新的持权期下达独立降落，须另行发起。
- `ControlStatus.active_command_source_id`、`active_command_lease_generation` 和 `active_command_sequence` 表示当前执行指令的原始身份。视频节点、媒体目录和上位机投影都按原航点指令识别本轮，详见[视频协议](../video_service/README.md#机载进程与-ros-接口-33)。

机载有四个独立 systemd 服务。飞控服务监督 `MAVROS + Odin + extnav + onboard_control` 四组件；避障服务监督规划器、桥及后端管理器；视频、Tag 修正分别独立运行。独立服务的进程故障不通过 systemd 依赖停止飞控，但控制器会按任务需要处理定位、规划或校准不可用的状态。

地面 GUI、`ground-media.service` 和隔离 SITL 各自管理生命周期。`environment.py` 负责实机连接、检测和维护，`process_manager.py` 只管理本实例启动的进程。地面站通过 [Session](../visual_simulation/session.py) 终止仿真、核对落地并等待记录归档。正式实机连接不启动远端机载进程。服务模板见 [system/systemd/](../system/systemd/)，入口见 [scripts/onboard/](../scripts/onboard/) 和 [scripts/ground/](../scripts/ground/)。

## 配置、仿真与构建

`config/aircraft.local.env` 选择 `uav001`、`uav002`、`uav003` 或 `simulation`；对应的 `config/aircraft/<编号>/` 保存控制、导航、安装外参、相机和规划参数。本机路径与依赖由 `host.local.env` 提供，地面媒体和上位机连接也使用本机配置。档案代表参数选择，不能据此假定设备装有全部相机或 FPGA；缺少硬件的独立功能可不部署。配置入口见 [配置索引](../config/README.md)。

地面站、工作台和后台实验共用[隔离栈](../visual_simulation/sitl/stack.py)。ArduCopter SITL 接收模拟 Odin 和外部定位，复用 MAVROS、`onboard_control` 与地面 ROS 客户端。仿真 ROS 图仅在私有命名空间内使用域 231 / LOCALHOST，实机默认域 0 / SUBNET。上位机巡检使用样例媒体，默认无图、校准点保持 5 秒。视觉模式需虚拟图像与真实校准服务。原生规划按需加载，仿真不验证实机视觉或板卡。

构建分为主 ROS 工作区、`drivers/odin`、外部 CPU 规划器、生产 extnav 工作区和可选 FPGA 工作区。它们通过生成接口与 overlay 连接。跨架构设备各自原生构建。构建入口见 [机载部署](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)，验证选择见 [tests/README.md](../tests/README.md)。

本次飞行 3.12 和视频 3.3 需成套升级，所有使用 `guided_interfaces` 的进程均须重建并重启。开发分支上缺少 `lease_grant_sequence` 的中间构建也须重建。进行中的任务和录像应先结束，新持权期另开录像。

## 修改功能时从哪里入手

| 修改目标 | 优先入口与关联范围 |
| --- | --- |
| 界面、操作可用性、状态展示 | `ground_station_core/qt_ui/`；状态来自 `ros_controller.py`，不要在显示层另建飞行权威 |
| 新增高层命令或状态字段 | `guided_interfaces` → `ros_controller.py` → `onboard_control`；同时检查上位机映射、仿真与接口消费端 |
| 跟踪、参考或航点行为 | `reference_generator.cpp`、`dob_controller.cpp`、`onboard_control_node.cpp`；避障衔接查 `avoidance_execution.cpp` |
| 定位、安装关系或坐标模式 | Odin 的 `fcu_odometry.h`、extnav 的 `math.hpp` 与节点、控制器 `navigation_frame.cpp`；共同核对逐机配置 |
| Tag 算法或自动校准流程 | `correction_native` / `correction_service`；自动飞行衔接另查 `waypoint_calibration.cpp` 和 `tag_search_execution.cpp` |
| 避障算法或新规划后端 | 地图/搜索改独立 CPU 工程或 FPGA 模块；协议/坐标接入改桥；执行行为改控制器 |
| 媒体采集、处理或交付 | 机载查 `onboard_video_node.py` / `onboard_media.py`；地面查 `ground_media.py` / `ground_relay.py`；外部交付查 `public_stream.py` / `remote_ftp.py` |

更细的源码导航见 [代码地图](code-map.md)。本文描述职责和连接关系；算法精度、实际飞行表现及每台设备已加载的版本，需要各自验证，不能从架构图推定。
