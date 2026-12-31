<!-- Ground station deployment and ROS distribution compatibility. -->
# 地面站部署（Ubuntu 22.04 / 24.04）

地面支持 Ubuntu 22.04/Humble 和24.04/Jazzy；当前正式飞机使用24.04/Jazzy。
实机通信优先保持两端 ROS 发行版一致，跨发行版 DDS 需重新验证。
机载安装、串口/overlay 和台架核验见[机载部署](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)。

## 安装

先安装目标发行版 ROS、编译工具、FFmpeg/ffprobe、v4l2-ctl、匹配架构的 MediaMTX，
视频依赖见[地面视频部署](../video_service/deploy/GROUND_VIDEO_DEPLOYMENT.md)。
在普通用户目录检出 RotorStack。示例沿用现有工作区名称，已有部署无需改名。

```bash
git clone https://github.com/xldoooooo/ros2-ardupilot-mavros-control.git ros2-ardupilot-mavros-control
cd ros2-ardupilot-mavros-control
bash scripts/ground/setup_ground_station.sh
```

安装器创建项目 `.venv`，构建接口、模型、修正包与地面离线轨迹库，检查环境并安装菜单。缺少 Eigen、pybind11、Python 开发包或 `libxcb-cursor0` 时会尝试用 sudo/apt 补齐。安装期间不启动 MAVROS、不访问真实串口、不发送飞行命令。

## 本机配置

`config/host.local.env` 不入 Git，用于 `GROUND_STATION_ROS_DISTRO`、
`GROUND_STATION_PYTHON`、overlay 路径、`GROUND_STATION_HARDWARE_DOMAIN_ID` 等本机设置；
参照 `config/host.local.env.example`。不依赖旧用户配置目录或 shell 初始化文件。
地面启动不读取飞机 `onboard.env`。实机 domain 默认0，应与飞机一致；231保留本地仿真。

隔离 SITL 要求 Ubuntu 24.04 / ROS 2 Jazzy。按[仿真安装](ground-station-deployment.md#媒体与本地仿真)准备飞控二进制和默认参数，使用 `--with-sitl` 安装。不在 Humble 上启动仿真。

## 启动与验证

```bash
bash scripts/ground/start_ground_station.sh --check-environment
bash scripts/ground/start_ground_station.sh
```

在 Jazzy 上使用「启动仿真」或带 `--isolated-simulation` 的桌面入口验证 UI、航点和媒体，见[工作流](simulation-workflow.md)。
实机台架保持拆桨、未解锁，独立 Wi-Fi 图标只做被动通信检查；“连接实机服务”会申请租约并
写入确认的 GPS 原点。实机解锁和起飞只能由用户手动执行。

开机自启、独立服务与日志见[启动与日志](startup-and-logs.md)。
