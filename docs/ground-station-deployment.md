<!-- 从空白 Ubuntu 地面机安装桌面、媒体与本地仿真。 -->
# 新地面站部署（Ubuntu 24.04 / ROS 2 Jazzy）

项目只维护 HP 笔记本和新 mini（mini2）两台地面站。旧 mini 已退役，不再参与同步、部署或验收。

## 桌面与构建依赖

按 [ROS 2 Jazzy 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)配置软件源。下列命令安装桌面地面站所需组件，包含内嵌预览。已有 ROS 桌面版也可沿用。

```bash
sudo apt update
sudo apt install -y git build-essential cmake pkg-config \
  python3-colcon-common-extensions python3-venv python3-dev python3-pytest \
  python3-opencv python3-numpy python3-yaml \
  libopencv-dev libeigen3-dev pybind11-dev libxcb-cursor0 ffmpeg v4l-utils \
  ros-jazzy-ros-base ros-jazzy-ament-cmake-python ros-jazzy-rosidl-default-generators \
  ros-jazzy-geographic-msgs ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-ros \
  ros-jazzy-visualization-msgs ros-jazzy-pybind11-vendor
```

按[视频部署说明](../video_service/README.md#地面站视频依赖ubuntu-2404--amd64)安装目标架构的 MediaMTX。随后从项目仓库根目录执行：

```bash
bash scripts/ground/setup_ground_station.sh
```

默认安装 `ground_station`，无需指定界面版本，也无需 RViz2 和 robot_state_publisher。

安装脚本创建 `.venv`、构建接口、模型与校准相关的五个 ROS 包，执行包级测试并安装菜单入口。宿主无需构建机载控制器或 Odin 驱动。`correction_native` 使用 Ubuntu 的 `python3-opencv` 和匹配的开发头文件与动态库。

默认安装会在本机编译[离线 BIN 索引器](../visual_simulation/flight_log/README.md)。升级后可在项目根目录单独运行 `.venv/bin/python -m visual_simulation.flight_log.build`。构建失败时仍可打开已有记录。[GUI 依赖](../requirements-gui.txt)不含 pymavlink，只有选择 `--with-sitl` 才会安装[隔离遥测依赖](../visual_simulation/sitl/requirements.txt)。
地面站安装同时构建[自由飞行离线预览](free-flight.md)的 C++ 扩展。已有地面站可单独运行 `bash scripts/ground/build_free_flight.sh` 后重开，机载端无需安装。

GitHub 直连不可用时，可在与远端核对过 `main` 的开发机用 `git bundle create project.bundle main` 生成源码包，在目标用 `git clone -b main project.bundle <项目目录>` 安装，并把 `origin` 改回项目的 GitHub URL。构建仍在目标机执行。

## 媒体与本地仿真

本地仿真另需 ROS 2 Jazzy 和 [ArduPilot SITL](https://ardupilot.org/dev/docs/setting-up-sitl-on-linux.html)。新机可以在 ArduPilot 仓库运行 `./waf configure --board sitl`、`./waf copter`。运行时同一根目录只需 `build/sitl/bin/arducopter` 和 `Tools/autotest/default_params/copter.parm`。在 `config/host.local.env` 中设置 `ARDUPILOT_ROOT`，或使用项目同级的 `ardupilot`、`~/ardupilot`、`~/ArduPilot`、`/opt/ardupilot`、`/usr/local/src/ardupilot`。已有的 `GROUND_STATION_SIM_VEHICLE` 仅用于推导根目录。显式指定的目录缺文件时会报错。

首次安装仿真时补充下面的依赖，然后使用 `--with-sitl` 一次构建地面站和隔离飞行栈。

```bash
sudo apt install -y nlohmann-json3-dev util-linux mount iproute2 geographiclib-tools \
  ros-jazzy-ament-cmake-gtest ros-jazzy-libmavconn ros-jazzy-mavros \
  ros-jazzy-mavros-extras ros-jazzy-mavros-msgs ros-jazzy-tf2 ros-jazzy-tf2-msgs
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
test -s /usr/share/GeographicLib/geoids/egm96-5.pgm \
  || test -s /usr/local/share/GeographicLib/geoids/egm96-5.pgm
bash scripts/ground/setup_ground_station.sh --with-sitl
```

安装器可在无 Git 的源码目录重复运行。宿主只从 `src` 和 `correction_service` 发现构建包，忽略以往的隔离快照。安装中的 ROS 环境检查仅用域 231 和本机发现，不改现场配置。若最后的诊断只报命名空间权限不足，按[隔离仿真授权](#隔离仿真授权)处理后重跑诊断即可。

已有地面站时，在仓库根目录载入与桌面启动壳相同的路径配置，再执行构建和诊断。仅在运行隔离仿真的机器上构建，勿复制其他主机的二进制。

```bash
source scripts/lib/runtime_common.bash
runtime_source_environment_file "$PWD/config/host.local.env"
.venv/bin/python -m pip install -r visual_simulation/sitl/requirements.txt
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

### 桌面入口、媒体和可选规划

- 更新本工作区原样生成的应用菜单可执行 `.venv/bin/python -m ground_station_core.startup`。右击图标选择「隔离仿真」，或直接运行 `bash scripts/ground/start_ground_station.sh --isolated-simulation`。用法见[原窗口启动](../visual_simulation/station.md#在原窗口启动)。默认菜单与登录自启仍按原配置启动。
- 集中媒体接收、HTTP/FTP 与 RTSP 由独立的 `ground-media.service` 提供。运行 `bash video_service/deploy/install_ground_media.sh` 安装并启动。核对新生成的 `config/ground/media.json` 的媒体根与 `public_host`。GPU 准备和实际解码验收见[地面视频部署](../video_service/deploy/GROUND_VIDEO_DEPLOYMENT.md)。
- 需要[原生规划](../visual_simulation/station.md#圆柱演示与执行路径)时，按[避障构建入口](../src/avoidance_bridge/README.md#构建与启动)准备同级 CPU 规划器及其依赖，再执行 `VISUAL_SIM_AVOIDANCE=1 bash visual_simulation/build_sitl.sh --source`。无图直线和视觉巡检均可单独运行。媒体样例路径见[仿真巡检说明](simulation-workflow.md#媒体与配置)。

## 启动与验收

在桌面应用菜单选择 `ground_station` 或执行 `bash scripts/ground/start_ground_station.sh`。自启入口见[启动与日志](startup-and-logs.md)。

新机在独立验收时可在 `config/host.local.env` 设置 `UPSTREAM_WS_AUTO_CONNECT=0`，待明确上位机地址与设备编号后再启用；实机自动连接在地面站顶栏设置。现场配置和凭据使用本机文件，入口见[配置索引](../config/README.md)。

确认主窗口实际打开、媒体服务可下载或解码测试样本。隔离安装按[回环验收](simulation-acceptance.md)检查 SITL、MAVROS、机载控制模拟节点和两轮交付。装有 CPU 规划器时另验[圆柱和执行路径](../visual_simulation/station.md#圆柱演示与执行路径)。检查内嵌的[航线预览](ground-station-gui-validation.md#操作入口)。自动化回归按[测试说明](../tests/README.md)构建及运行。实机与生产上位机联调单独验收。

无现场服务时可在临时回环对端核验定时和视觉两种模式。下列命令会安装测试所用的只读 FTP 依赖。回归使用临时站点、样例和配置，如有其他仿真在运行，请等待控制锁释放。

```bash
.venv/bin/python -m pip install -r video_service/requirements-media.txt
bash tests/run.sh --tests tests/runtime/replay_station_inspection.py
```

HZ WSL 若出现定位或校准中断，先核对本轮 `timeline.jsonl` 的 `clock_step`、WSL 的 `timedatectl timesync-status` 和 Windows 的 `w32tm /query /status`。交付定时器使用单调时钟，图像与里程计仍需时间戳对齐。参见[回拨复现和保护范围](simulation-acceptance.md#交付时钟回拨)。
