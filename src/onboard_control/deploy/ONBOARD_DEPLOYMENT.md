<!-- Native onboard deployment, independent services and operational maintenance. -->
# 机载部署与维护

当前目标为 Jetson Orin NX、Ubuntu 24.04、ROS 2 Jazzy、aarch64。全新系统先按
[新机清单](JETSON_NEW_MACHINE_CHECKLIST.md)及[依赖说明](ONBOARD_DEPENDENCIES.md)准备。
实机解锁、起飞只能由用户手动执行；编译和隔离测试不代表硬件或飞行验收。

## 检出、配置与构建

在部署用户自己的目录检出 RotorStack。示例保留 `ros2-ardupilot-mavros-control` 目录名，
以匹配逐机配置中的 OpenCV 和地图路径。已有现场仓库保留原路径及本地修改，不使用 reset/clean
或整仓覆盖。目标机必须原生构建，不能复制开发机 `build/`、`install/` 或跨架构二进制。

```bash
git clone --filter=blob:none --no-checkout \
  https://github.com/xldoooooo/ros2-ardupilot-mavros-control.git ros2-ardupilot-mavros-control
cd ros2-ardupilot-mavros-control
git sparse-checkout init --no-cone
git sparse-checkout set '/.gitignore' '/project_configuration.py' \
  '/src/guided_interfaces/' '/src/correction_interfaces/' '/src/onboard_control/' \
  '/src/avoidance_bridge/' '/src/correction_native/' '/line_follow/' '/drivers/' '/config/' '/system/' \
  '/correction_service/' '/video_service/' '/scripts/onboard/' '/scripts/lib/' '/scripts/diagnostics/'
git checkout main
```

`config/aircraft.local.env` 选择 `AIRCRAFT_ID`；现场参数集中在
`config/aircraft/<AIRCRAFT_ID>/`，本机依赖路径可写入不提交的 `config/host.local.env`。
确认 `onboard.env` 的 FCU 串口、波特率、ROS domain、`EXTNAV_OVERLAY_SETUP`，
Jetson 另设匹配 OpenCV ABI 的 `ODIN_CV_BRIDGE_SETUP`，见
[OpenCV overlay](JETSON_OPENCV_OVERLAY.md)。逐机地图、设备标定和机械外参不得跨机覆盖。

巡线使用同机 `correction/` 的下视标定和原生 `_correction_native`。控制启动文件默认查找
`line_follow/run.sh`，仅在需要巡线时启动读图进程。标定无效时巡线提示降级，必需校准和寻码按原保护处理。
[共享采集](../../../docs/downcam-sharing.md)由同用户的第一个读者启动，无需新增常驻服务。
请配套升级 `correction_interfaces`、`correction_service`、`correction_native`、`line_follow/` 和本机录像脚本，
保留逐机镜头、外参及 Tag 表。启用前按[航点工作流](../../../docs/tag-waypoint-workflow.md)核对前后净空。
接口 3.12 保留[持权代次](../../../docs/architecture.md)，保留路径跟随参考编号 5，新增运动保护锁定值、状态和控制采样。旧版客户端无法控制。控制器、避障桥、地面站及仿真消费者均须配套重建，巡线还需核对双向能力字段。
见[巡线设计与边界](../../../docs/line-follow.md)。

```bash
./src/onboard_control/deploy/onboard_workspace.sh show-config
./src/onboard_control/deploy/onboard_workspace.sh deps-check
./src/onboard_control/deploy/build_onboard_control.sh --verify
```

`deps-check` 只读；正常构建会补装缺少的 Eigen/JSON 开发包，再增量构建项目 Odin、
飞行/修正接口、控制节点、修正服务和避障桥。完整依赖仍由前置安装器准备。
构建使用所选独立 CPU 规划器 overlay（`AVOIDANCE_WORKSPACE`，默认相邻
`dyn_small_obs_avoidance-ros2`），该工作区须先按[避障指南](../../avoidance_bridge/README.md)准备。
不加 `--verify` 时只构建；底层 `onboard_workspace.sh` 可单独执行 `build/test/smoke/verify`。

隔离 smoke 使用 localhost、非零独立 ROS domain 和专用 MAVROS 前缀，不连接硬件。
当前成功摘要必须为 `interface=3.12, fcu_connected=false, armed=false, setpoint_messages=0`。
构建不重启任何已运行服务；需在维护窗口重启对应进程使新产物生效。

## 四组件飞控服务

```bash
./scripts/onboard/start_onboard_control.sh --check
./src/onboard_control/deploy/install_onboard_service.sh --install-only
```

`--check` 只发现配置、串口和安装入口，不连接设备。所有 overlay 加载后，主入口核对
`guided_interfaces`、`onboard_control` 的实际 ament 前缀和包版本。显式配置的
`EXTNAV_OVERLAY_SETUP` 优先于已加载的同名桥；未配置时仍沿用可见桥或自动发现。
检查可执行文件和生成接口来源见[只读诊断](../../../docs/code-map.md#验证与按需资料)。

安装器 `--install-only` 仍执行构建、
测试和隔离 smoke，安装机载与导航重启 unit、polkit 和 Odin USB 规则，不启用或启动服务，适合硬件未接齐的新机。
硬件及 extnav 核验完成后，在未解锁维护窗口运行不带选项的安装器，将执行 `enable --now`。
安装器拒绝更新 active 飞控 unit，须先确认飞机状态再停止服务。

前台使用：

```bash
./scripts/onboard/start_onboard_control.sh
./scripts/onboard/stop_onboard_control.sh
```

四组件为 MAVROS、项目 Odin、extnav 和 onboard_control；systemd unit 为
`ros2-ardupilot-onboard.service`。重复实例会拒绝启动。MAVROS 或控制器退出时清理本组。
Odin 或 extnav 退出时保留 MAVROS 与控制器，让[定位保护](../../../docs/odom-map.md#odin-保护)
有机会发出并核对 LAND。监督脚本等本机控制器新报在线、已落地、未解锁且未控制后才退出，
随后由 systemd 按失败策略重启。若无法确认，保留控制进程并提示人工检查，见 `ground.log`。
Ctrl+C 或停止脚本结束组件；日志在 `/tmp/ros2_ardupilot_onboard/<时间戳>/`。
`READY` 要求同一条状态中的 FCU 连接、未解锁、遥测配置、推力语义、本地位姿及任务定位均有效。
等待超时会保留受监督组件，原因见 `readiness.log`，不能把进程存在当成已就绪。

完整入口检查实际 MAVROS TIMESYNC 参数，恢复被禁用的 MAVLINK 同步频率并等待有效
`/mavros/timesync_status`。onboard 自动维护必要消息频率、读取 `GUID_OPTIONS` 和
`MOT_THST_HOVER`，不自动解锁/起飞。`priority_parameter_reads` 可关闭额外按名只读请求；
自定义路由/目标或签名链需同步配置，见 `control.yaml`。

分组件入口在 `scripts/onboard/components/`：`start_link.sh`、`start_mavros.sh`、
`start_odin.sh`、`start_extnav.sh`；Odin 固定使用项目 `drivers/odin/install`，
旧 `ODIN_OVERLAY_SETUP` 不再选择驱动。

## 独立服务与导航

| 功能 | 部署入口 | unit / 说明 |
| --- | --- | --- |
| 视频 | `video_service/deploy/install_onboard_video_service.sh` | `video-service.service`；[媒体与相机配置](../../../video_service/README.md)。 |
| AprilTag 修正 | `correction_service/deploy/install_correction_service.sh` | `odin-correction.service`；启动 idle、不自动开相机；[接口与配置](../../../correction_service/README.md)。 |
| extnav | `correction_service/deploy/install_extnav_correction.sh` | 独立工作区原生构建，安装前停止飞控链；[实现](../../../correction_service/extnav_patch/README.md)。 |
| CPU 避障 | `build_avoidance.sh` 后运行 `install_avoidance_service.sh` | `ros2-ardupilot-avoidance.service`；[配置与验证](../../avoidance_bridge/README.md)。 |

视频、修正和避障分别启停，不能对飞控 unit 加 `Requires/PartOf/BindsTo` 形成共同故障域。
视频/修正也支持各自安装器的 `--install-only`。MediaMTX 由依赖安装器按架构安装，仓库不携带其二进制。
机载缓存及地面集中媒体目录以当前媒体配置为准，不使用历史 `/home/share` 路径。

Odin 显式选模式：`start_odin.sh -c odom|slam|reloc|original`，也可传绝对 YAML 路径。
不传 `-c` 时机载脚本读取 `navigation.env` 的 `NAVIGATION_MODE=odom|map`，map 对应 reloc。
地图必须先在 `odin/reloc.yaml` 配置存在、可读、非空的绝对路径。

运行中模式切换使用地面站导航开关或 `scripts/onboard/switch_navigation_mode.sh map|odom`。
切换需新鲜状态证明 FCU 已连接、未解锁、已落地、无飞行/航点/Tag 任务；停止并恢复原运行的
飞控及避障，视频和修正不参与重启。按当前模式重启走同一流程。

完整安装已包含重启入口。已有 systemd 安装升级时，同步脚本、`system/systemd/` 中的重启模板和
`system/polkit/` 中的规则后，在原工作区以机载服务用户执行一次以下命令。安装需要管理员授权，
只更新重启模板和规则，重载 systemd 配置，不构建、不启停现有服务。

```bash
./src/onboard_control/deploy/install_onboard_service.sh --install-restart-worker
```

运行时无需 sudo 或登录桌面。polkit 仅授权该账号启动 `ros2-ardupilot-navigation-switch@odom.service`
和 `@map.service` 两个实例，以及启动、停止 `ros2-ardupilot-onboard.service` 和
`ros2-ardupilot-avoidance.service`。后台进程以同一普通账号运行，独立于被重启的服务，按工作区
的 `aircraft.local.env`、机型 `onboard.env` 和 `host.local.env` 读取配置。新设环境变量请写入对应配置。
日常重启使用地面站或上述脚本，保留落地复核。失败不自动回滚，检查
`/tmp/ros2_ardupilot_onboard/navigation-switch/` 和 `journalctl -u ros2-ardupilot-navigation-switch@odom.service`。

模式事实来自 `/odin1/navigation_status`，不是配置文件；详见
[odom/map](../../../docs/odom-map.md)及[Tag 航点工作流](../../../docs/tag-waypoint-workflow.md)。
map 与 active Tag 修正组合尚未支持。

## ROS 网络与台架核验

正式 Jazzy 链默认 `ROS_DOMAIN_ID=0`、`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`。
飞机、地面站及诊断终端必须在进程启动前使用一致 domain；231 保留本地仿真。
地面站 domain 由 `host.local.env` 的 `GROUND_STATION_HARDWARE_DOMAIN_ID` 指定。
Humble 使用 `ROS_LOCALHOST_ONLY=0`，跨发行版 DDS 不保证兼容，不能沿用 Jazzy/Jazzy 结论。

各服务最多等 30 秒局域网 IPv4，超时告警后离线继续；不等待外网或 NTP。
网络稍后恢复时，在未解锁状态重启受影响服务恢复发现。离线后重新联网并发生校时，应在人工
解锁前等待系统时钟与 MAVROS TIMESYNC 稳定并复核定位。

台架保持拆桨、未解锁：先读 `/onboard_control/status` 和 `/mavros/state`，再核对外部定位、
参数、位置/速度实测速率。GUI 独立 Wi-Fi 图标只做被动通信检查。“连接实机”取得租约后即保持会话，
满足地面维护条件时自动配置消息频率并确认 GPS 原点。展开“飞行自检”核对结果。请求 ACK 不能替代实际频率或定位精度。

## 更新与 MAVROS 维护

干净的 sparse checkout 可执行：

```bash
./src/onboard_control/deploy/onboard_workspace.sh update
./src/onboard_control/deploy/build_onboard_control.sh --verify
```

更新使用 `git pull --ff-only`，不覆盖本地修改；完整 checkout 直接使用 Git 同步。
接口变更必须同时更新地面站、地面媒体服务、接口与消费端并原生重建，当前飞行接口为 3.12、独立视频为 3.3、
correction 接口包为 2.1.0，事务协议仍为 2.0。旧进程须重启。仅拉取源码不会更新已安装 unit；入口路径改变时重跑相应安装器。

Jazzy MAVROS 2.15.1/2.16.0 的参数重试及插件参数加载修复由以下入口安装独立 overlay：

```bash
./src/onboard_control/deploy/install_mavros_param_fix.sh
```

安装器使用固定版本及 SHA-256 校验，不覆盖 `/opt/ros/jazzy`，不自动重启服务。
在所选 `onboard.env` 设置 `MAVROS_OVERLAY_SETUP`，重启后核对实际加载的
`libmavros_plugins.so` 路径和 `/mavros/setpoint_raw` 的 `thrust_scaling=1.0`。
移除此配置并重启可回退系统版；MAVROS 升级后重新评估 ABI，不复用旧版本 overlay。
项目保留 node.launch 的版本默认命名空间，避免 2.14/2.16 差异导致话题路径错误。

补丁含遥测诊断，日志为 `$ROS_LOG_DIR/mavros-telemetry-*.log`（默认 `~/.ros/log/`），
与 `onboard-control-diagnostics-*.log` 配对分析。`MAVROS_EVENT` 是慢调用或入口间隔，
`MAVROS_INFLIGHT` 是未返回调用；`gap_ms` 含上一调用耗时，不能直接当作串口断流。
源码入口为 `mavros_diagnostics/` 和 `patches/mavros-telemetry-diagnostics.patch`。

GitHub 直连受限可从可联网开发机建立临时反向 SOCKS 隧道，例如
`ssh -R 127.0.0.1:19080 drone-refresh`，在飞机当前命令设置
`HTTPS_PROXY=socks5h://127.0.0.1:19080`；不写入全局代理。

## 飞控热重启

GUI“飞行自检”中的“重启飞控”和机载 `scripts/onboard/reboot_fcu.sh` 共用 FlightCommand，仅允许新鲜
未解锁、已落地、空闲无任务状态。脚本使用项目 `.venv` 和短租约，地面站已持权时需先断开。
重启只作用于飞控，不重启计算机，不恢复旧任务。

成功分为飞控启动时钟回退的重启证据，以及定位/原点/参数/遥测恢复并稳定的链路证据；ACK
本身不代表成功，也不触发自动重发。最多等待90秒，只恢复此前从飞控回读的 GPS 原点。
USB 消失后重新枚举不在此恢复范围。维护入口为 `src/onboard_control/src/fcu_reboot.cpp`
和 `src/onboard_control/scripts/reboot_fcu_client.py`（均相对项目根目录）。
