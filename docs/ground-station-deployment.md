<!-- 从空白 Ubuntu 地面机安装桌面、媒体与本地仿真。 -->
# 新地面站部署（Ubuntu 24.04 / ROS 2 Jazzy）

项目只维护 HP 笔记本和新 mini（mini2）两台地面站。旧 mini 已退役，不再参与同步、部署或验收。

## 桌面与构建依赖

按 [ROS 2 Jazzy 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)配置软件源。下列命令适用于两版共存。只运行 V5 时，可将 `ros-jazzy-desktop` 替换为 `ros-jazzy-ros-base ros-jazzy-cv-bridge ros-jazzy-image-transport`，其余依赖保持不变。

```bash
sudo apt update
sudo apt install -y git build-essential cmake pkg-config \
  python3-colcon-common-extensions python3-venv python3-pytest \
  python3-opencv python3-numpy python3-yaml \
  libopencv-dev libpcl-dev libusb-1.0-0-dev libssl-dev libyaml-cpp-dev \
  libeigen3-dev nlohmann-json3-dev pybind11-dev libxcb-cursor0 \
  ffmpeg v4l-utils geographiclib-tools \
  ros-jazzy-desktop ros-jazzy-mavros ros-jazzy-mavros-extras \
  ros-jazzy-ament-cmake-gtest ros-jazzy-ament-cmake-pytest \
  ros-jazzy-eigen3-cmake-module ros-jazzy-pcl-conversions ros-jazzy-pybind11-vendor

sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
test -s /usr/share/GeographicLib/geoids/egm96-5.pgm \
  || test -s /usr/local/share/GeographicLib/geoids/egm96-5.pgm
```

按[视频部署说明](../video_service/README.md#地面站视频依赖ubuntu-2404--amd64)安装目标架构的 MediaMTX。随后从项目仓库根目录执行：

```bash
bash scripts/ground/setup_ground_station.sh
```

只运行 V5 时，使用 `bash scripts/ground/setup_ground_station.sh --ui v5`，然后从新版菜单或 `./scripts/ground/start_ground_v5.sh` 启动。此选项跳过 RViz2 和 robot_state_publisher 的依赖检查，不改变默认启动版本和登录自启。要恢复旧版可视化，安装 `ros-jazzy-rviz2`、`ros-jazzy-robot-state-publisher` 后重新执行无参数安装命令。

安装脚本创建 `.venv`、原生构建基础 ROS 包、执行包级测试并安装桌面菜单入口。`correction_native` 使用 Ubuntu 的 `python3-opencv` 和匹配的开发头文件与动态库。`requirements-gui.txt` 限定 MAVProxy 版本，避免其 PyPI OpenCV 依赖覆盖系统绑定。

GitHub 直连不可用时，可在与远端核对过 `main` 的开发机用 `git bundle create project.bundle main` 生成源码包，在目标用 `git clone -b main project.bundle <项目目录>` 安装，并把 `origin` 改回项目的 GitHub URL。构建仍在目标机执行。

## 媒体与本地仿真

- 集中媒体接收、HTTP/FTP 与 RTSP 由独立的 `ground-media.service` 提供。运行 `bash video_service/deploy/install_ground_media.sh` 安装并启动。核对新生成的 `config/ground/media.json` 的媒体根与 `public_host`。GPU 准备和实际解码验收见[地面视频部署](../video_service/deploy/GROUND_VIDEO_DEPLOYMENT.md)。
- 本地仿真需要桌面地面站之外的 [ArduPilot SITL](https://ardupilot.org/dev/docs/setting-up-sitl-on-linux.html)。按上游说明安装依赖并在目标机运行 `./waf configure --board sitl`、`./waf copter`。地面站会查找 `~/ardupilot`、项目同级 `ardupilot` 等目录下的 `Tools/autotest/sim_vehicle.py`，也可在 `config/host.local.env` 指定 `GROUND_STATION_SIM_VEHICLE`。若按上游说明使用独立虚拟环境，可同时用 `GROUND_STATION_MAVPROXY` 指向该环境的 `bin/mavproxy.py`，使仿真使用同一 Python 环境。
- 仿真避障需要独立 CPU 规划器。按[避障构建入口](../src/avoidance_bridge/README.md#构建与启动)准备项目同级 `dyn_small_obs_avoidance-ros2` 后，执行 `bash src/onboard_control/deploy/build_avoidance.sh`。仿真媒体样例目录见[仿真巡检说明](simulation-workflow.md#媒体与配置)。

## 启动与验收

在桌面应用菜单选择旧版或新版 V5。原命令 `bash scripts/ground/start_ground_all.sh` 默认打开旧版，切换方法见[启动与日志](startup-and-logs.md)。

新机在独立验收时可在 `config/host.local.env` 设置 `UPSTREAM_WS_AUTO_CONNECT=0`，待明确上位机地址与设备编号后再启用；实机自动连接在地面站顶栏设置。现场配置和凭据使用本机文件，入口见[配置索引](../config/README.md)。

确认主窗口实际打开、媒体服务可下载或解码测试样本，然后在地面站手动初始化本地仿真，检查 SITL、MAVROS、机载控制模拟节点和避障演示。旧版检查独立 RViz2 窗口，V5 检查内嵌的[航线预览](ground-station-gui-validation.md#操作入口)。自动化回归按[测试说明](../tests/README.md)构建及运行。实机与生产上位机联调单独验收。
