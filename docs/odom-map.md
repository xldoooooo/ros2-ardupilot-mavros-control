<!-- Navigation coordinate conventions and the small set of implementation entry points. -->
# odom / map 任务坐标

飞行接口 3.5 支持起飞前选择 odom 或 Odin 重定位 map。地图使用 Odin SLAM 保存的 bin；
不在飞行中切换工作模式、坐标系或地图。地面站、CSV 和 WebSocket 的航点数值不随模式切换改写，
发送时按飞机报告的当前任务坐标解释。起飞高度同样是当前任务坐标系的绝对目标 Z；
odom 任务直接沿用 FCU 本地 ENU，不是 Odin IMU 原始 odom。手动速度和已有返航点保持 FCU 本地语义。

起飞沿 FCU 本地竖直方向求交目标 Z 平面，水平位置不变；按解锁后的 Home 相对高度换算飞控命令，
完成判断和悬停共用解析后的本地目标。`control.yaml` 的 `minimum_takeoff_rise_m` 默认 `0.2`，
实际上升量不足时拒绝并提示最低目标 Z；原 20 m 限制作用于实际上升量，不限制绝对任务 Z。
机载请求 `GLOBAL_POSITION_INT` 5 Hz 取得 Home 相对高度，不依赖地面站计算或修改飞控参数。

## 坐标关系

Odin 原始高频里程计与实时 SLAM 点云在 `odom`，原生 TF 是 `odom ← map`。
记 `T_OM=(R_OM,t_OM)`，FCU 本地原点偏移为既有 extnav 的常量 `b=odin_xyz`：

```text
p_local = R_OM * p_map + t_OM + b
p_map   = inverse(R_OM) * (p_local - t_OM - b)
```

航点与采点均以 **FCU 中心** 为参考。Host SDK 已右乘固定安装外参得到 `T_OF=T_OI*T_IF`，
并处理旋转杆臂速度和标准 FCU body twist；extnav 只保留 `p_local=p_OF+b` 的历史常量原点偏移。
安装仰角只改变传感器到机体的姿态转换，不再次倾转 Odin 已调平的世界点云。

MAVROS 消息原有的 `map` 名称仍表示 FCU 本地值；不能用于推断 Odin 地图坐标。
map 模式下只读预览使用 `fcu_local`，由机载发布静态 `odom ← fcu_local`、平移 `-b`，
避免与 Odin 的真实 map TF 同名。odom 模式保留原显示行为。
航点与轨迹显示使用零时间戳查询最新 TF；MAP 机体位姿先按最新 `map ← fcu_local` 转入显示系，
模型 TF 保留状态源时刻，兼容 Odin 设备启动秒与控制状态墙钟不同的配置，不改写原生 TF 或控制输入。

## Odin 保护

依赖 Odin 的飞机在 `control.yaml` 开启 `require_odin`。机载直接观察发往 MAVROS 的
`vision_pose/pose`，复用高频原始里程计和 extnav 辅助输出。开始自主控制前要求超时窗口内有两帧
源时间递增的有效 vision。超时用本机单调时钟，沿用 `pose_timeout_seconds`，当前三架配置均为 0.50 秒。

已解锁且机载正在控制时，以下情况结束当前任务、停止姿态输出并锁存 LAND 请求。

- vision 超时，且已有的原始流中断或两路辅助输出同时中断。全部定位流缺失也触发保护。
  其他定位流仍在更新时，启动中尚未发现的话题不作为第二条断流证据。
- vision 持续收到无效或不推进的样本，跨越整个超时窗口。
- 已锁定的驱动连接、模式或地图改变，或 extnav 更换会话导致已用的 Tag 基准失效。

只缺一路观测、驱动心跳过期、位置跳变、运动时坐标不变、位移与速度积分不符、飞控与
外部定位水平偏差等只在 `navigation_detail` 提醒。飞控 `SYS_STATUS` 中已存在且启用的视觉定位或
AHRS 明确报错也只告警。该状态不能证明 EKF 正在融合外部定位。地图 TF、Tag 和巡线自身的检查继续生效。
同一 extnav 会话内正常应用 Tag 修正不触发换会话保护。飞控和 Odin 共用数据，无法独立判定慢漂。

LAND 未回读时沿用避障保护重试机制。外部接管后不再重试。飞控确认落地且已解除武装才清除
LAND 锁，原任务不会自行恢复。LAND 由飞控执行，不能保证定位失效后仍可垂直原地降落。
飞控断连期间保留本架次的导航身份、地图跳变基准与航点配置锁。

## 配置与切换

- 安装外参：`config/aircraft/<AIRCRAFT_ID>/odin_extrinsics.yaml`，由本机 `config/aircraft.local.env` 选择飞机。
  共享 `/**/ros__parameters` 的 `pitch_cam` 定义 `R_FI=Ry(pitch_cam)`，单位弧度；上仰为负 pitch，roll/yaw 保持零。
  `odin_x/y/z` 是 FCU 到 Odin IMU 的向量，以 FCU FLU 表达，单位米。
  refresh 固定上仰25°配置对应 `-0.4363323129985824`，`auto_installation: false`，不再自适应。
  相机外参独立采用 `correction/extrinsics.yaml` 的 `T_fcu_camera`，不再维护相机到 Odin 的第三套安装外参。
- 地图：`config/aircraft/<AIRCRAFT_ID>/odin/reloc.yaml` 的 `relocalization_map_abs_path`。
  必须先提供存在的 bin；地图文件放 `drivers/odin/maps/`，不提交 Git。
- 默认选择：`config/aircraft/<AIRCRAFT_ID>/navigation.env` 的 `NAVIGATION_MODE=odom|map`。
  不传 `-c` 时完整、分步启动均读取该选择；显式 `-c odom|reloc` 可覆盖本次启动。
- 地面站开关调用 `/onboard_control/set_navigation_mode`，需持权、未解锁、已落地且无任务。
  二次确认后脚本退出原飞行栈及原运行的避障，再按原运行情况重启；视频、修正服务独立。
  systemd 部署由独立的普通用户进程执行重启，运行时无需 sudo。旧机按[机载部署指南](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md#独立服务与导航)
  一次性安装重启模板与 polkit 规则。失败原因见机载状态及工作进程日志。

### 按当前定位模式重启

展开地面站顶栏「飞行自检」，选择「重启机载服务」。飞机放到起飞点并静止后，在实机已持权、飞控在线、落地、未解锁且空闲时确认。同模式重启允许本地位置无效或高度不一致，切换定位模式仍要求本地位置有效。机载脚本还会复核落地状态和 Tag 作业。

该按钮向同一个定位切换服务提交当前 odom 或 map 模式。工作脚本停止机载控制、MAVROS、extnav 和 Odin，按原来的 systemd 或手动方式重新启动，并恢复原先运行的避障。飞控本身不重启。脚本会将当前模式写入 `navigation.env`，临时指定的自定义 YAML 不会随重启保留。

界面等待连接或租约中断，再确认同模式的导航状态、飞控连接和控制权恢复。重连提示不能证明原点已经归零。请核对本地坐标、高度、航向和已有航点，map 模式仍沿用地图原点。机载服务已离线时无法通过此入口启动。

驱动 `/odin1/navigation_status` 提供设备 mode 设置 ACK、map 路径、连接 session、首次定位证据和 TF 年龄。
机载以实际运行状态识别模式，不能仅凭地面开关或配置文件宣称定位成功。

## 维护入口

| 功能 | 源码 |
| --- | --- |
| 坐标数学、小修正的连续偏移 | `src/onboard_control/include/onboard_control/navigation_frame.hpp` |
| 定位健康、目标转换、模式切换服务 | `src/onboard_control/src/navigation_frame.cpp` |
| 定位流断流和告警、故障注入 | `src/onboard_control/src/odin_health.cpp`、`tests/flight/test_odin_health.py` |
| 航点提交、起飞前校验、状态输出 | `src/onboard_control/src/onboard_control_node.cpp` |
| 规划目标撤销重发、遇障悬停通道重查 | `src/onboard_control/src/avoidance_execution.cpp` |
| 固定安装姿态、杆臂、速度与协方差 | `drivers/odin/src/odin_ros_driver/include/fcu_odometry.h` |
| 世界修正与既有局部原点 | `correction_service/extnav_patch/src/extnav_to_vision_pose.cpp`、`include/extnav_bridge/math.hpp` |
| 地面重启事务 | `scripts/onboard/switch_navigation_mode.sh`，前后发布者与会话核对见 `scripts/lib/navigation_evidence.py` |
| GUI / 上位机坐标适配 | `ground_station_core/ros_controller.py`、`qt_ui/`、`upstream/` |
| RViz 机体时间与轨迹显示 | `src/guided_sim/scripts/pose_to_tf.py`、`avoidance_preview.py` |

修改 RViz 桥脚本后，地面站需重新构建 `guided_sim` 并重启预览进程；运行依赖由包内 `tf2_geometry_msgs`、`tf2_ros` 声明。
飞机掉线恢复并完成连接维护后，地面站只重开已打开的硬件 RViz 进程组，清除 Odin 设备秒归零前的显示缓存；
控制租约、ROS 会话及其他本地进程保持，未使用预览时不会自动打开窗口。

地图原航点始终保留，机载转换后检查本地 Z `[0.1,50]m`。正常小修正累计到配置精度后，
直线叠加连续位置/速度/加速度偏移，自主避障撤销旧目标再规划，遇障悬停先重新检查新通道再应用偏移。
仅地图 TF 跳变或定位暂时不可用且本地定位仍可信时，取消原任务并制动悬停，默认 15 秒后 LAND。
同一身份下导航条件恢复后取消该降落倒计时，保持悬停等待新指令。不会自动切回 odom 或恢复旧任务。
开启 `require_odin` 后，驱动会话、模式或地图改变等[确认失效](#odin-保护)优先请求 LAND。
阈值在 `control.yaml` 的 `navigation_*`，不与 FCU 遥测时效混用。

**TODO：map 与 Odin-Tag 的组合尚未适配。** map 要求 extnav 无 active Tag 修正，GUI 禁用 Tag 入口；
odom 的 Tag apply 支持非零固定安装角。切换和构建均不等于完成实飞或绝对定位精度验收。
