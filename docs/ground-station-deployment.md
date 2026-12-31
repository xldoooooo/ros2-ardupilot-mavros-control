<!-- 从空白 Ubuntu 地面机安装桌面、媒体与本地仿真。 -->
# 新地面站部署（Ubuntu 24.04 / ROS 2 Jazzy）

项目只维护 HP 笔记本和新 mini（mini2）两台地面站。旧 mini 已退役，不再参与同步、部署或验收。

## 桌面与构建依赖

按 [ROS 2 Jazzy 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)配置软件源。地面站使用内置预览。需要精简桌面依赖时，可将 `ros-jazzy-desktop` 替换为 `ros-jazzy-ros-base ros-jazzy-cv-bridge ros-jazzy-image-transport`，其余依赖保持不变。

```bash
sudo apt update
sudo apt install -y git build-essential cmake pkg-config \
  python3-colcon-common-extensions python3-venv python3-dev python3-pytest \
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

默认安装 `ground_station`，无需指定界面版本，也无需 RViz2 和 robot_state_publisher。

安装脚本创建 `.venv`、原生构建基础 ROS 包、执行包级测试并安装桌面菜单入口。`correction_native` 使用 Ubuntu 的 `python3-opencv` 和匹配的开发头文件与动态库。`requirements-gui.txt` 限定 MAVProxy 版本，避免其 PyPI OpenCV 依赖覆盖系统绑定。
地面站安装同时构建[自由飞行离线预览](free-flight.md)的 C++ 扩展。已有地面站可单独运行 `bash scripts/ground/build_free_flight.sh` 后重开，机载端无需安装。

GitHub 直连不可用时，可在与远端核对过 `main` 的开发机用 `git bundle create project.bundle main` 生成源码包，在目标用 `git clone -b main project.bundle <项目目录>` 安装，并把 `origin` 改回项目的 GitHub URL。构建仍在目标机执行。

## 媒体与本地仿真

隔离飞行栈是可选组件。先准备本机的 `build/sitl/bin/arducopter` 和 `Tools/autotest/default_params/copter.parm`。在 ROS 2 Jazzy 上首次安装可执行 `bash scripts/ground/setup_ground_station.sh --with-sitl`。不需要旧 GPS 和旧演示启动链时，追加 `--without-mavproxy`，此时使用 [核心依赖](../requirements-gui-core.txt)，不安装 MAVProxy 和它依赖的 future。该选项不会卸载原有软件包。使用桌面右键的「隔离仿真」入口。

安装器可在无 Git 的源码目录重复运行。宿主只从 `src` 和 `correction_service` 发现构建包，忽略以往的隔离快照。安装中的 ROS 环境检查仅用域 231 和本机发现，不改现场配置。若最后的诊断只报命名空间权限不足，按[隔离仿真授权](#隔离仿真授权)处理后重跑诊断即可。

已有地面站时，在仓库根目录载入与桌面启动壳相同的路径配置，再执行构建和诊断。仅在运行隔离仿真的机器上构建，勿复制其他主机的二进制。

```bash
source scripts/lib/runtime_common.bash
runtime_source_environment_file "$PWD/config/host.local.env"
bash visual_simulation/build_sitl.sh --source
.venv/bin/python -B -m visual_simulation.sitl.versions
```

构建命令将本机源码构建到新的 `visual_simulation/local/stack-*`，成功后才切换 `local/stack`。有 Git 时省略 `--source` 使用 HEAD，也可指定版本。无 Git 的部署目录默认使用本地源码。诊断命令只读核对宿主及所选隔离栈的接口、Python 模块、机载程序、原生 extnav 桥、ArduCopter 与默认参数，无需启动 ROS 图。可用 `VISUAL_SIM_STACK` 选择已构建目录，`ARDUPILOT_ROOT` 直接指定 ArduPilot 根目录。Linux 需允许非特权用户创建私有命名空间，详见[仿真依赖](../visual_simulation/README.md#按需安装)。

### 隔离仿真授权

请在实际启动地面站的普通用户会话中运行诊断。诊断和窗口预检均调用[同一启动器](../visual_simulation/sitl/enter_namespace.sh)创建临时命名空间，启用回环、挂载私有 `/dev/shm` 后立即退出。若已通过，不必安装额外规则。

若 Ubuntu 报 `unshare` 或 `uid_map` 权限错误且确认为 [AppArmor 用户命名空间限制](https://documentation.ubuntu.com/release-notes/24.04/#unprivileged-user-namespace-restrictions)，由桌面用户在可信项目目录执行以下命令。只在安装和卸载时使用 sudo。

```bash
bash visual_simulation/install_sitl_profile.sh --check
sudo bash visual_simulation/install_sitl_profile.sh --install
source scripts/lib/runtime_common.bash
runtime_source_environment_file "$PWD/config/host.local.env"
.venv/bin/python -B -m visual_simulation.sitl.versions
```

[安装脚本](../visual_simulation/install_sitl_profile.sh)只为管理员持有的 `/usr/local/libexec/ros2-ardupilot-sitl` 加载 `/etc/apparmor.d/ros2-ardupilot-sitl`。启动器限 root 和安装用户的主组执行，接受探测或启动隔离工作进程两个动作。不向系统 bash、Python、unshare 全局授权，不改 sysctl。运行时检查文件所有权、权限和内容。只使用受信任的工作区、隔离栈和依赖。

停用并结束隔离会话后可用 `sudo bash visual_simulation/install_sitl_profile.sh --remove` 卸载。升级时若启动器版本不符，先卸载再安装。文件被手工修改时脚本停止，先核实改动。权限不可用只影响隔离仿真，禁止回退至宿主 ROS 图。

### 媒体服务与旧仿真

- 更新本工作区原样生成的应用菜单可执行 `.venv/bin/python -m ground_station_core.startup`。右击图标选择「隔离仿真」，或直接运行 `bash scripts/ground/start_ground_station.sh --isolated-simulation`。用法见[原窗口启动](../visual_simulation/station.md#在原窗口启动)。默认菜单与登录自启仍按原配置启动。
- 集中媒体接收、HTTP/FTP 与 RTSP 由独立的 `ground-media.service` 提供。运行 `bash video_service/deploy/install_ground_media.sh` 安装并启动。核对新生成的 `config/ground/media.json` 的媒体根与 `public_host`。GPU 准备和实际解码验收见[地面视频部署](../video_service/deploy/GROUND_VIDEO_DEPLOYMENT.md)。
- 本地仿真需要桌面地面站之外的 [ArduPilot SITL](https://ardupilot.org/dev/docs/setting-up-sitl-on-linux.html)。按上游说明安装依赖并在目标机运行 `./waf configure --board sitl`、`./waf copter`。地面站会查找 `~/ardupilot`、项目同级 `ardupilot` 等目录下的 `Tools/autotest/sim_vehicle.py`，也可在 `config/host.local.env` 指定 `GROUND_STATION_SIM_VEHICLE`。若按上游说明使用独立虚拟环境，可同时用 `GROUND_STATION_MAVPROXY` 指向该环境的 `bin/mavproxy.py`，使仿真使用同一 Python 环境。
- 仅旧避障演示需要另装独立 CPU 规划器。按[避障构建入口](../src/avoidance_bridge/README.md#构建与启动)准备项目同级 `dyn_small_obs_avoidance-ros2` 后，执行 `bash src/onboard_control/deploy/build_avoidance.sh`。仿真媒体样例目录见[仿真巡检说明](simulation-workflow.md#媒体与配置)。

## 启动与验收

在桌面应用菜单选择 `ground_station` 或执行 `bash scripts/ground/start_ground_station.sh`。自启入口见[启动与日志](startup-and-logs.md)。

新机在独立验收时可在 `config/host.local.env` 设置 `UPSTREAM_WS_AUTO_CONNECT=0`，待明确上位机地址与设备编号后再启用；实机自动连接在地面站顶栏设置。现场配置和凭据使用本机文件，入口见[配置索引](../config/README.md)。

确认主窗口实际打开、媒体服务可下载或解码测试样本。隔离安装按[回环验收](simulation-acceptance.md)检查 SITL、MAVROS、机载控制模拟节点和两轮交付。仅安装旧链及独立规划器时另验避障演示。检查内嵌的[航线预览](ground-station-gui-validation.md#操作入口)。自动化回归按[测试说明](../tests/README.md)构建及运行。实机与生产上位机联调单独验收。
