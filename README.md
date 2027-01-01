# RotorStack

An integrated software stack for rotorcraft autonomy, flight control and simulation.

RotorStack 是基于 ROS 2 和 ArduPilot 的旋翼无人机软件平台。实机与软件在环仿真（SITL）共用[地面站和机载控制器](docs/architecture.md)，可以在同一界面规划航线、手动操纵和验证自主飞行任务。

- **地面站**基于 PySide6，支持航线编辑、三维预览、实时遥测和飞行控制，也可通过 WebSocket 接收上位机任务。
- **机载控制**使用 PD+DOB 跟踪航迹，支持 Odin 定位、AprilTag 校准和视觉巡线。[odom/map 航点](docs/odom-map.md)可选直线飞行、遇障悬停或自主避障。
- **[仿真与评测](visual_simulation/README.md)**支持隔离 SITL、三维场景、多相机成像、扰动注入和飞行回放。
- **[自动巡检示例](docs/simulation-workflow.md)**展示如何按航点抓拍，并通过[媒体服务](video_service/README.md)直播、录像和下载影像。

当前部署环境为 Ubuntu 24.04 和 ROS 2 Jazzy，机载计算机使用 Jetson Orin NX。

**实机解锁与起飞只能由用户手动操作。构建、静态检查与 SITL 结果不能替代实机验收。**

## 地面站

按[地面站部署指南](docs/ground-station-deployment.md)安装 ROS 2、编译工具和媒体依赖。在仓库根目录运行以下命令即可启动地面站。

```bash
./scripts/ground/setup_ground_station.sh
bash scripts/ground/start_ground_station.sh
```

默认地面站为 `ground_station`，也可在应用菜单中按此名称启动。航线预览内嵌在主窗中，地面站和本地 SITL 无需 RViz2。开发机可选装 [UE5 数字孪生](docs/digital-twin-usage.md)，在飞行页预览场景、观察当前仿真或实机估计，也可离线回放。

安装脚本建立项目 `.venv`、构建 ROS 包并执行检查。需要本地 SITL 时再安装 MAVROS，运行安装脚本时加 `--with-sitl`。桌面登录自启和自动连接飞机的配置见[启动与日志](docs/startup-and-logs.md)。

按[隔离 SITL 安装说明](docs/ground-station-deployment.md#媒体与本地仿真)构建后，右击应用菜单的 `ground_station` 选择「隔离仿真」，或运行 `bash scripts/ground/start_ground_station.sh --isolated-simulation`。可在[同一窗口](visual_simulation/station.md#在原窗口启动)手动飞行、编辑航点或连续执行样例巡检。这个入口关闭实机和上位机自动连接，默认无图，每个校准点等待 5 秒。

在普通窗口点击「启动仿真」也会打开同一套设置，可选[上位机巡检](docs/simulation-workflow.md)。本地 SITL 仅在私有网络内使用 ROS domain 231，实机会话默认使用 domain 0。可选[视觉校准、科研操作和圆柱场景](visual_simulation/station.md#视觉和科研操作)。上位机通过 [WebSocket](docs/websocket/上位机-WebSocket%20对接.md) 发送高层任务，机载控制器负责执行。

## 机载部署

按[新机检查清单](src/onboard_control/deploy/JETSON_NEW_MACHINE_CHECKLIST.md)和[机载部署指导](src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)安装依赖、选择逐机配置并在目标机原生构建；不得复制开发机的 `build/`、`install/` 或其他架构二进制。

```bash
./src/onboard_control/deploy/build_onboard_control.sh --verify
./scripts/onboard/start_onboard_control.sh --check
```

飞控、避障、视频与 Tag 修正分别使用独立 systemd 服务。部署入口和使用方法分别见：

- [机载控制与飞控服务](src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)
- [CPU 避障桥](src/avoidance_bridge/README.md)与[可选 FPGA 模块](fpga_avoidance/README.md)
- [视频与集中媒体服务](video_service/README.md)
- [AprilTag 修正服务](correction_service/README.md)与[航点自动校准](docs/tag-waypoint-workflow.md)

## 配置与开发

本机 `config/aircraft.local.env` 选择 `uav001`、`uav002` 或 `simulation`；参数在 `config/aircraft/<编号>/`，本机依赖路径在 `config/host.local.env`。修改运行参数后重启对应服务，通常无需重建；接口或源码变更需原生重建。同步时保留目标机的标定、地图路径和本机环境。

- [配置索引](config/README.md)：控制、相机、MAVROS、Odin 与地面媒体配置。
- [Odin 驱动](drivers/odin/README.md)：项目维护源码与独立构建入口；点云配置位于逐机 Odin YAML。
- [odom/map 导航](docs/odom-map.md)：坐标链、模式切换与导航维护入口。
- [测试说明](tests/README.md)：项目环境、测试选择与隔离验证。

地面媒体服务独立于 GUI 运行，默认提供 HTTP 8090、只读 FTP 2121 和 RTSP 8554；实际地址由本机媒体配置指定。下载路径相对于媒体 `root/public`，不再使用飞机旧 `/home/share`。

[手工部署与现场笔记](docs/README-manual.md)保留了旧版说明和调试记录，使用历史路径和命令前请核对当前环境。

## 致谢

RotorStack 最初基于 Sidharth Mohan Nair 的 [ros2-ardupilot-sitl-hardware](https://github.com/sidharthmohannair/ros2-ardupilot-sitl-hardware) 项目开发。感谢原作者以及 ROS 2、ArduPilot 和 MAVROS 社区。
