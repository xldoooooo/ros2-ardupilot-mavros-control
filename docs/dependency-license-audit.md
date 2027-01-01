<!-- 按交付物区分源码、同进程依赖、独立进程与环境，供拆包、替换和放行使用。 -->
# RotorStack 依赖许可审查与迁移路线

2027-01-01，源码基线 `e7d4b743`。以下是工程审查和开发估算，未改变任何授权。对外分发前，由权利人或法律顾问确认作品边界、授权链和交付条件。

## 先决定要交付什么

**整仓、完整安装和完整闭环仍涉及 GPL。** 仓内有 GPLv3 的 FPGA 工作区，CPU 避障桥跨入外部 GPL 包，视觉和录像进程加载强互惠库，三维工作台使用 GPLv3 或商业授权的 Qt Quick 3D。移除 pymavlink 解决了日志和遥测的特定依赖，其他路径仍在。

**在审查的源码和实测路径中，未发现必须使用的 AGPL 组件。** 本机字体可选项和桌面推荐链中有 AGPL 包。`/proc` 采样看不到所有数据文件，也不能覆盖未触发的插件，整机镜像需另做文件级清点。

| 交付边界 | 本次判断 | 优先处理 |
| --- | --- | --- |
| 内部自用，未向其他主体提供副本 | 可以继续开发。仅运行 GPL 程序通常不产生向公众发布项目源码的义务 | 记录授权和修改，保留组件边界。另查网络服务、外包、客户试用和专有协议 |
| 单独的控制节点、BIN 读取器或遥测桥 | 本次未见这些入口直接依赖 GPL 专用运行库。控制节点仍有 LGPL 传递依赖 | 固定组成，保留 BSD、MIT 等声明，核查头文件、运行库例外和实际插件 |
| 地面站、机载应用、视频及仿真 | 不能按无强互惠依赖放行 | 先隔离规划接口，统一视觉和编解码构建，处理 Qt 三维组件 |
| Git 源码、离线安装包、UE 包或整机镜像 | 是不同的分发对象，均不能从进程检查直接推断合规 | 按对象生成物料清单，保留对应文本、源码和再分发授权。从白名单生成发布包 |

建议先让**自有应用和交付包不依赖 GPL/AGPL 授权**，允许履行 LGPL、MPL 的义务，外部独立软件单列。若保留三维和可选绘图，已取得商业 Qt 授权约需 **36–72 人日**，替换 Quick 3D 约需 **48–96 人日**。若连开发机、工具链、飞控和系统镜像都不允许使用 GPL，需更换平台及仿真基准，见[成本与取舍](#成本与取舍)。

## 判定口径

- **直接与间接。** 直接引用包括源码、链接、导入、插件和运行时执行的脚本。沿它们继续解析依赖。更换一个调用、关闭一个菜单、改用动态链接，都不能证明对应组件从交付物消失。
- **进程与作品。** 同一地址空间内的链接、绑定、插件和复制实现优先审查。使用标准、公开协议且可独立替换的进程通常更易分开。还要看交换内容、专用接口、控制关系与共同交付方式。独立进程是证据之一，不能用进程号自动判定。参见 [GPLv3 第 5 节与聚合](https://spdx.org/licenses/GPL-3.0-only.html)及 [GNU FAQ](https://www.gnu.org/licenses/gpl-faq.html#MereAggregation)。
- **GPL 与 AGPL。** 对外提供受覆盖的组合程序时，检查许可证兼容性、版权与变更声明、许可全文和对应源码提供方式，包括相应构建及安装脚本。GPLv3 的特定用户产品还要核实安装信息。独立程序随包交付仍有各自的义务。[GPLv2](https://opensource.org/license/gpl-2-0) 和 GPLv3 的分发条件有差异。[AGPLv3 第 13 节](https://spdx.org/licenses/AGPL-3.0-only.html)还要求修改版在支持远程网络交互时，向与其交互的用户提供获取该版本对应源码的显著途径。普通网络调用不会自动覆盖所有客户端。
- **弱互惠和例外。** [LGPL 2.1](https://opensource.org/license/lgpl-2-1) 和 [LGPL 3](https://spdx.org/licenses/LGPL-3.0-only.html) 需按版本保留声明、文本、受覆盖库及修改的对应源码等，允许为调试修改版而逆向工程。优先使用可实际替换的兼容共享库，静态链接或锁定设备另查重链接材料与安装信息。[MPL 2.0](https://www.mozilla.org/en-US/MPL/2.0/FAQ/) 主要约束受覆盖文件，分发可执行形式须告知如何取得相应源码。[EPL](https://www.eclipse.org/legal/epl-2.0/)、CDDL、字体与工具例外按各自条款处理。多选许可记录实际选项，组合许可须同时满足。

## 项目源码和同进程路径

### 源码与规划器

| 入口 | 实际边界 | 可执行措施 |
| --- | --- | --- |
| 根仓库 | 11 份 ROS 清单中 9 份声明 Apache 2.0，2 份声明 GPLv3。根目录无统一 LICENSE。初始提交 `4a35e4a8` 含 Apache 2.0 全文，`5b7584a3` 删除该文件。[README 致谢](../README.md#致谢)不能代替许可全文 | 回溯保留、修改和第三方文件，按 [Apache 2.0 第 4 节](https://www.apache.org/licenses/LICENSE-2.0) 补适用文本、原有声明、修改标记及适用的 NOTICE。未查清权属前，不能给整个仓库统一改证 |
| [FPGA 工作区](../fpga_avoidance/PROVENANCE.md) | [GPLv3 文本](../fpga_avoidance/LICENSE)及两个包的声明随 43 个受控文件交付。`COLCON_IGNORE` 仅阻止常规构建发现。Python 后端也导入 `path_planning` | 先从发布源和默认构建中排除。项目作者完成适配与系统集成，第三方原创范围为板端 Ising/QUBO 优化器。按文件核实后由有权者另授许可，单独核实板端、接口及可选 `kaiwu_bridge`。旧版授权不被撤销 |
| CPU 规划器 | 相邻工作区 `dyn_small_obs_avoidance-ros2@8b4630c9` 的 `path_planning` 与 `path_searching` 声明 GPL-3.0-only。规划节点单独运行。[桥接 CMake](../src/avoidance_bridge/CMakeLists.txt) 和 [C++](../src/avoidance_bridge/src/avoidance_bridge.cpp) 使用其消息与服务，实物直接需要 `libpath_planning__rosidl_typesupport_cpp.so`，继而需要生成的 C 库 | 单独确认 `PlanResult`、`PolynomialSegment`、`PlanMotion`、`SetGoal` 定义及生成物授权。不能仅凭生成器或包名判断每个输出的版权。未见独立授权时按高风险阻断 |
| 启动和测试 | [避障 launch](../src/avoidance_bridge/launch/avoidance.launch.py) 用 `runpy.run_path` 在自身 Python 进程执行规划器的 `parameter_config.py`。[桥接测试](../src/avoidance_bridge/test/test_bridge_ros.py) 导入其消息。控制器与桥为不同进程 | 优先取得宽松授权的独立接口包。否则根据功能需求重新定义最小 ROS 消息和服务，把旧类型转换放到规划器侧，项目用本地配置加载器。用合成数据覆盖坐标、单位、时间、取消、过期结果和故障降级 |

拆分后检查 [构建选择](../scripts/lib/build_dependencies.bash)、[机载构建](../src/onboard_control/deploy/onboard_workspace.sh)、[测试构建](../tests/build_native.sh) 和 [测试环境](../tests/run.sh)。当前默认机载与完整原生测试构建包含桥，地面站默认构建不包含桥，[隔离 SITL](../visual_simulation/build_sitl.sh) 仅在 `VISUAL_SIM_AVOIDANCE=1` 时构建桥。分离基础与避障配置，缺少后端时禁止启用需要避障的任务，保留其他功能和明确提示。若仍运行旧后端，完整避障功能仍依赖 GPL 软件。

### 视觉、校正与媒体

本机有三套不同的 FFmpeg。下表依据各自进程映射、`DT_NEEDED` 和实际 `avcodec_license()`、`avcodec_configuration()`。`PyAV` 的 Python 元数据、系统 `ffmpeg -version` 都不能代表另外两套库。

| 本机入口 | 实测结果 | 处理 |
| --- | --- | --- |
| `python3-opencv` 4.6.0，`cv2` | `opencv_videoio → libavcodec.so.60` 自报 GPL 2 或更高，启用 `--enable-gpl`，还加载 x264、x265、Xvid | [OpenCV 源码](https://opencv.org/license/)为 Apache 2.0，但本机组合含 GPL。校正服务、任务和标定进程均会受影响 |
| `_correction_native`、`uvc_camera_node`、Odin 节点、`cv_bridge` | `opencv_imgcodecs → GDAL → Poppler`、`GDAL → SpatiaLite → librttopo`、`TIFF → libjbig` 均通向 GPL 库。另见 `GDAL → libmysqlclient`，需核对 GPLv2 和特定 FOSS 例外 | 即使没有链接 videoio 仍然存在。参见 Ubuntu 的 [imgcodecs](https://packages.ubuntu.com/noble/libopencv-imgcodecs406t64) 与 [JBIG-KIT 授权](https://www.cl.cam.ac.uk/~mgk25/jbigkit/) |
| [绘图](../visual_simulation/plots.py)、[UE 画面分析](../visual_simulation/ue/rig_journey.py) | 本机 Matplotlib 会导入 Pillow 10.2.0。`PIL._imaging` 直接链接 [libimagequant](https://pngquant.org/lib/) 2.18.0（GPLv3+ 或商业）并经 TIFF 加载 JBIG，单独导入即可复现 | [重建 Pillow](https://pillow.readthedocs.io/en/stable/installation/building-from-source.html) 时排除未授权的 libimagequant，并复用已审的 TIFF 或关闭支持。仅导出数值时可不装绘图工具 |
| `av` 16.1.0 wheel | 绑定声明 BSD-3-Clause。自带 `libavcodec-*.so.62` 自报 LGPL 3 或更高，启用并实际链接、加载 `libx264-*.so.165` 和 `libx265-*.so.215`，同时含 OpenH264 | [FFmpeg 许可表](https://www.ffmpeg.org/doxygen/8.0/md_LICENSE.html)将 x264、x265 列入 GPL 外部库。[PyAV 讨论](https://github.com/PyAV-Org/PyAV/issues/2270)提及商业例外，未取得覆盖本版本、架构和下游的授权证明。列为未决高风险 |
| PySide6 6.11.1 的 `QMediaPlayer` | Qt 媒体插件带 `libavcodec.so.61`，本机自报 LGPL 2.1 或更高，单测未载入 x264/x265 | 可单独按 LGPL 核查。[预览](../video_service/camera_app/live_view.py)还有按需导入 PyAV 的路径，需按场景复测 |
| `/usr/bin/ffmpeg` 与 `ffprobe` | 独立进程，均链接系统 GPL 栈。除视频编码外还可见 [Rubber Band](https://breakfastquay.com/rubberband/license.html)、[FFTW](https://www.fftw.org/faq/section1.html)、vid.stab、libcdio 等 | 仅调用命令与进程内链接分开审查。要做到无 GPL 运行和分发，探测工具、测试生成器及回退路径也要更换 |

**处理顺序**

1. 为 amd64 与目标 arm64 各建立一套可追溯的媒体构建。按 [FFmpeg 指南](https://www.ffmpeg.org/legal.html)关闭 GPL 和 nonfree，禁用自动探测后按需启用解复用、解码、编码和协议。需要限定 LGPL 版本时另查 `version3` 与所有外部库。用这套库重建 PyAV、FFmpeg 和 ffprobe，锁定构建参数、加载目录、哈希及源码。
2. 让 Python 与 C++ 使用同一套 OpenCV。保留 ArUco、标定与需要的图像算法，禁用 GDAL，不需要 TIFF 时禁用它，保留时重建不含 JBIG 的 TIFF。逐项核实其他图像插件。按需求关闭 videoio 的 FFmpeg、GStreamer 后端或指向已审版本。同步修改 [OpenCV 选择器](../src/correction_native/prepare_opencv.py)、Odin、cv_bridge 及 PCL/VTK 的实际链接与开发包来源，检查 JetPack ABI。只换成 headless wheel 不保证可用或合规。
3. 统一 [CPU 中继](../video_service/relay_cpu.py)、[巡检录像](../visual_simulation/inspection_media/rig_video.py)、[外发](../video_service/public_stream.py)、[下视](../video_service/downcam_live.py)、[中继探测](../video_service/ground_relay.py)、[仿真媒体](../ground_station_core/upstream/simulation_media.py)、[成片](../visual_simulation/factory/film.py)和测试的编码器选择。能原样转封装时优先直通。按设备验证 VAAPI、QSV 或 NVENC，并提供经验证的软件回退，例如 [OpenH264](https://www.openh264.org/faq.html)。重新设定码率、关键帧和时基。编解码专利、二进制分发与驱动授权另查。
4. [可选旧相机栈](../src/onboard_control/deploy/ONBOARD_DEPENDENCIES.md)安装 GStreamer base、good、bad。本机 bad 候选依赖有 MPEG 编码、DVD 等组件。[GStreamer](https://gstreamer.freedesktop.org/documentation/frequently-asked-questions/licensing.html)框架的 LGPL 不覆盖插件链接的所有库，按插件白名单复测实际管线。当前校正采集不要求这组额外安装。

### Qt 与三维界面

[GUI 依赖](../requirements-gui.txt)会安装 PySide6、Essentials、Addons 和 shiboken6。[主窗](../ground_station_core/qt_ui/main_window.py)离线打开时未见 Quick 3D 或 GPL 媒体库。[工作台](../visual_simulation/workbench/world_panel.py)按需进入 [render3d](../visual_simulation/render3d.py)、[工厂几何](../visual_simulation/factory/quick.py) 和 [World.qml](../visual_simulation/workbench/World.qml)。已观测到 `libQt6Quick3D.so.6`。[Qt Quick 3D](https://doc.qt.io/qt-6.11/qtquick3d-index.html) 及其 [6.11.1 源文件](https://github.com/qt/qtquick3d/blob/v6.11.1/src/quick3d/qquick3dgeometry.h) 明确为商业授权或 GPLv3。

- 只保留普通 UI 时，按 [Qt 模块许可](https://doc.qt.io/qt-6.11/licensing.html) 精简 Qt 与绑定。Core、GUI、Widgets 等可走 LGPLv3，须实践[用户替换与调试权](https://www.qt.io/licensing/open-source-lgpl-obligations)。本机 Addons 还含 Charts、Graphs、Data Visualization、Network Authorization、Virtual Keyboard。Essentials 亦含 [Lottie](https://doc.qt.io/qt-6.11/qtlottieanimation-index.html) 和 [Quick Timeline](https://doc.qt.io/qt-6.11/qtquicktimeline-index.html)。这些 GPLv3 或商业模块随包存在和应用实际加载应分别记录。
- 保留三维功能可采购覆盖 Qt、Python 绑定、开发人员与分发方式的商业授权，核对既有开发历史和授权生效范围。或把渲染实现换成现有 EGL 能力配合 Qt OpenGL，保留场景数据与交互接口，补测相机投影、轨迹、选取和回放。另起使用原 GPL 模块的进程不能达到完全移除目标。

### 控制、通信和离线日志

- `onboard_control_node` 没有直接链接规划器。实测 `tracetools → liblttng-ust → libnuma`，涉及 [LTTng-UST](https://github.com/lttng/lttng-ust/blob/master/LICENSE) 和 [libnuma](https://github.com/numactl/numactl/blob/master/README.md) 的 LGPL。若连 LGPL 也排除，需禁用 ROS 跟踪后重建依赖并复测。仍须处理 glibc 等。ROS 清单不能替代对底层库的检查，例如 KDL vendor 与 KDL 本身授权不同。
- ROS 2 Jazzy 的 rclcpp、rclpy、当前 Fast DDS 等以 Apache/BSD 类许可为主。Eigen 以 [MPL 2.0](https://libeigen.gitlab.io/pages/licensing_faq/) 为主。核对实际头文件，统一使用 `EIGEN_MPL2_ONLY` 可阻止选入受限制模块，不能消除 MPL。nlohmann/json、pybind11、Boost、PCL、yaml-cpp 等按实际版本保留各自声明，另查 PCL 的 VTK、Qt 和 GDAL 开发依赖。
- [机载导航](../src/onboard_control/src/navigation_frame.cpp) 使用 MAVLink 枚举，[SITL 遥测](../visual_simulation/mavlink_io/) 链接 `libmavconn`。本机 [MAVROS 2.14.0](https://github.com/mavlink/mavros/blob/2.14.0/LICENSE.md) 和 [现场补丁脚本](../src/onboard_control/deploy/install_mavros_param_fix.sh) 支持的 [2.15.1](https://github.com/mavlink/mavros/blob/2.15.1/LICENSE.md)、[2.16.0](https://github.com/mavlink/mavros/blob/2.16.0/LICENSE.md) 均提供 BSD 选项。保留 [BSD 全文](https://github.com/mavlink/mavros/blob/2.14.0/LICENSE-BSD.txt)、归属和补丁记录。MAVROS 节点单独运行，进程内使用其库与类型的部分也需保留声明。现场版本未实测。
- `ros-jazzy-mavlink` 2026.3.3 声明 LGPLv3，本机 `/opt/ros/jazzy/share/mavlink/COPYING.txt` 与[上游例外](https://github.com/mavlink/mavlink/blob/master/COPYING)说明生成代码嵌入二进制产品的 MIT 路径。保存版权与许可文本。单独核实手写辅助文件、生成器、原始定义和整套开发包。分发开发包与交付生成物适用范围不同。
- [BIN 读取器](../visual_simulation/flight_log/)使用自研索引和 NumPy。项目当前运行、安装和测试未发现依赖 pymavlink、DFReader 或 RFReader 的入口。历史研究或负向断言出现名字不构成依赖。另一个边界是[上游 ArduPilot 构建](https://github.com/ArduPilot/ardupilot/blob/5390960a9d1ed3232b655b41a707b07e06ed58b8/Tools/ardupilotwaf/mavgen.py)，本机源码的 `mavgen.py` 仍使用 pymavlink。

## 独立进程、工具与分发物

| 对象 | 使用与分发边界 | 要消除依赖时 |
| --- | --- | --- |
| [ArduPilot](https://ardupilot.org/dev/docs/license-gplv3.html) | [SITL 启动器](../visual_simulation/sitl/stack.py)启动独立的 `arducopter`，经 MAVLink 等接口交互。实机固件也单列。对外预装或附带 GPLv3 程序、固件、修改版或复制的默认参数文件应分别清点 | 将自有协议测试与 ArduPilot 兼容性验证分组。保留原闭环就仍使用 GPL。若彻底移除，需新飞控与仿真后端，重新验证参数、模式、任务、故障语义及固件依赖。仅换遥测库无法替代飞控 |
| [MediaMTX](https://github.com/bluenviron/mediamtx/blob/v1.20.0/LICENSE) | 独立 RTSP 服务。本机 v1.20.0 为静态 Go 构建，主项目 MIT，85 条 dep 记录含 1 个替换。实际使用的 [filepath-securejoin v0.6.1](https://github.com/cyphar/filepath-securejoin/blob/v0.6.1/README.md#license) 声明 BSD-3-Clause **与** MPL-2.0。`benburkert/openpgp` 的固定提交只查到 BSD 风格文件头，未确认完整授权链 | 随包附精确版本、替换记录、适用声明及受覆盖文件源码获取方式，复核该分支。若连 MPL 都排除，核查 Go 模块实际编入的文件，替换相应依赖或更换服务 |
| [Blender](https://www.blender.org/about/license/) | 仅离线建模、预览用。`blender` 可独立运行，但 [建模](../visual_simulation/factory/blender.py) 与 [预览脚本](../visual_simulation/factory/preview.py) 直接导入 `bpy`、`mathutils` 或 `_cycles`，按 Blender Python API 的 GPL 兼容要求单审。输出的 GLB、图片不会仅因使用 Blender 自动变成 GPL | 分离工具脚本与可授权成品。彻底去掉制作依赖需改为独立网格生成、glTF 导出和参考渲染，并核对原始模型、贴图及照片来源 |
| [UE 5.9](../visual_simulation/ue/README.md) | 数字孪生 Shipping 与地面站为不同进程。[Strawberry 插件](../visual_simulation/ue/StrawberrySim/Plugins/Strawberry/Source/Strawberry/Strawberry.Build.cs) 和加载进 UE 的库需遵循实际签署的 [Epic EULA 第 6(c) 条](https://www.unrealengine.com/en-US/eula/unreal)。重点检查 GPL、非单纯动态共享链接的 LGPL 和 CC BY-SA 内容 | 不把 GPL 编码器或规划器链接进 UE。审 Windows/Linux 实际包、插件、第三方文本、授权与玩家可见声明。本机 Linux 清单列出 ONNX Runtime、MsQuic、Vulkan 及字体，外层 `NOTICES.txt` 只列 FreeType，不能据此认定其他条款已齐 |
| NVIDIA 与图形 | [EGL](../visual_simulation/egl/) 与 [UE NVENC](../visual_simulation/ue/nvenc/) 使用本地编译模块。实际 `nvEncodeAPI.h` 有仅涵盖头文件的宽松声明。驱动、[CUDA](https://docs.nvidia.com/cuda/eula/index.html)、视频 SDK、JetPack、Windows 图形工具分别受其授权约束 | 区分用户安装的驱动和随包文件。审工具链、静态运行库和可再分发清单。不能以“硬编”推断整条媒体链的许可 |
| Odin 与资料 | [驱动](../drivers/odin/src/odin_ros_driver/CMakeLists.txt)按架构选择仓内 `liblydHostApi_amd.a` 或 `liblydHostApi_arm.a`，各 15 个目标文件。源包声明 Apache 2.0，需要核实是否覆盖 SDK、内含库及再分发。另有 libusb 等弱互惠库 | 索取供应商版本、SBOM 和授权范围。未核实时不随包提供静态库或含它的成品。可由有权使用的外部驱动发布标准 ROS 数据，或者依据获授权协议另行实现 |
| [联调服务](../dev/integration/websocket_test_demo/README.md) | JAR 属于外部服务，文件已在 Git。56 个内嵌 JAR 均匹配 Maven Central 同版本校验值。含 [Logback 1.2.3](https://logback.qos.ch/license.html) 的 EPL/LGPL、Jakarta 的 EPL 2.0 或 GPL 加 Classpath 例外、[juniversalchardet 1.0.3](https://central.sonatype.com/artifact/com.googlecode.juniversalchardet/juniversalchardet/1.0.3) 的 MPL 1.1。OpenJDK 另查适用文件的 Classpath 例外 | 主服务再分发权未核实。3 个旧组件的 POM 无许可字段，须查原件。排除 JAR、协议原件、历史演示和无权再发资料，复测改用依据获授权协议编写的本地模拟服务 |
| 字体与数据 | 两份 Bay Sans SC 子集及 [OFL.txt](../visual_simulation/ue/StrawberrySim/Content/Explore/OFL.txt) 均列入本机 UE 包清单。原字体、改名、声明按 [OFL 1.1](https://openfontlicense.org/open-font-license-official-text/) 处理。GeographicLib 代码与安装器下载的地球模型数据应分开 | 保留字体声明和便于接收者找到的文本，核查地理数据、GLB、uasset、照片、视频及协议文档的来源。来源空白不表示可自由分发 |

### 安装、构建和测试的间接依赖

- **安装。** [机载脚本](../src/onboard_control/deploy/setup_onboard_dependencies.sh)、[地面站指南](ground-station-deployment.md)、[地面站安装器](../scripts/ground/setup_ground_station.sh) 和 [媒体安装器](../video_service/deploy/install_ground_media.sh) 引入系统包、ROS、pip、下载的 MediaMTX 与数据集。地面站使用系统 Python 包，版本范围与 apt 候选会变化。`libpcl-dev → libvtk9-dev → libgdal-dev → libheif-dev → libx265-dev` 是本机开发依赖路径之一。干净安装也需审查开发库、推荐包和镜像内容。
- **AGPL。** `fontconfig-config` 的多选字体中有 [URW Base35](https://github.com/ArtifexSoftware/urw-base35-fonts/blob/master/LICENSE)，AGPLv3 特例允许在特定 PostScript/PDF 文档嵌字，不能泛化为可任意分发字体。可明确选择其他许可合适的字体。本机 `colcon-notification → notify2 → 推荐的桌面通知提供者 → 桌面组件 → libspectre → libgs10` 涉及 [Ghostscript](https://www.ghostscript.com/licensing/)。该路径含推荐及多选项，未发现项目直接调用它。检查最终镜像是否仍含 Ghostscript、jbig2dec、相关字典或字体，并核实是否实际使用。
- **工具。** Bash、Git、apt/dpkg、GNU make、GCC/binutils、coreutils、rsync、部分 util-linux、网络和跟踪工具均有 GPL 组件。通常单纯用它们构建、调用或测试不会把产物改为 GPL。复制工具、模板、运行库或基础镜像要另查。[GCC 运行库例外](https://spdx.org/licenses/GCC-exception-3.1.html)有适用条件。[Linux 内核规则](https://www.kernel.org/doc/html/latest/process/license-rules.html)区分普通系统调用、UAPI 头文件和内核本身。glibc 仍有 LGPL 义务。
- **Python。** NumPy、SciPy、PyYAML、Pillow、matplotlib、psutil、pyserial、websockets、pyftpdlib、pytest、pluggy、fontTools 等本机顶层元数据多为宽松许可。嵌套二进制仍须看实际文件，如 BLAS、Fortran 运行库、Embree/TBB 与图像编解码库。[Windows 美术依赖](../visual_simulation/ue/requirements-art.txt)固定 9 个根包，间接依赖仍未完全锁定。另核对演示里的 torch、MediaPipe、Paho 和厂商模块。未安装的可选项不作为运行实测。
- **测试。** [原生构建](../tests/build_native.sh)含桥和外部规划器，[运行入口](../tests/run.sh)在可用时叠加其工作区。[媒体夹具](../tests/support/simulation_peer.py)和[中继测试](../tests/video/test_ground_relay.py)显式使用 libx264。把普通单测、独立协议测试、外部兼容性测试、UE/美术及硬件验收分组。移除默认路径后仍要检查测试数据生成程序、缓存、CI 镜像和产物。

## 成本与取舍

以下为一名熟悉 ROS 2、C++、Python 与视频栈的工程师的**人日**估算。按已有源码、可获得目标设备、amd64 和一种 arm64/Jetson、复用现有测试计算。含开发和常规回归，不含采购、法务审签、厂商等待、实飞排期和安全认证。小计按串行工作量相加，实际周期取决于权利确认与跨端复测。

### 建议先做的应用交付版

自有应用及交付包移除未获替代授权的 GPL/AGPL 专用代码，允许可履约的弱互惠库。保留独立的用户侧飞控、规划器和系统工具，分离制作脚本和联调资料。不承诺整个运行环境零 GPL。

| 工作 | 人日 | 完成标准 |
| --- | ---: | --- |
| 权属梳理、分包白名单、独立许可与清单 | 3–5 | 基础、可选模块、外部程序和素材分别出包，未授权对象不流入交付物 |
| 独立规划接口、配置、外部适配和契约测试 | 6–12 | 没有旧 overlay 也能构建和测试基础应用，主程序不链接或执行旧包 |
| OpenCV、图像库、校正和 Odin 链路 | 7–14 | 两种架构的头库一致，实际链路不再加载上述 GPL 库 |
| FFmpeg、PyAV、探测工具的受控构建 | 5–10 | 独立可复现的库和 wheel，禁用未批准库及自动回流 |
| 编码器选择、CPU 回退、夹具与性能验证 | 6–12 | 保持必要的画面、时基、抓拍、延迟和回放语义 |
| Qt 商业授权已覆盖的集成，或移除三维功能并精简可交付模块 | 3–6 | 取得可追溯授权，或只交付获准文件。前者需先确认授权可用 |
| 双架构装机、回归、分发与物料检查 | 5–10 | 空环境安装、测试和安装后文件复核均通过 |
| **合计** | **35–69** | **保留商业 Qt 三维，或接受缩减功能** |

上述范围不含可选的绘图与美术分析工具。若保留它们，另计 **1–3 人日**处理 Pillow 及回归，商业 Qt 路线合计 **36–72 人日**。

不采购 Qt 且保留三维时，估计界面项改为 **15–30 人日**，合计 **47–93 人日**，含绘图与美术分析为 **48–96 人日**。仅交付已核清的控制节点、日志读取器和遥测桥，可先做 **5–10 人日**的最小包，功能不等同完整产品。若无法确认 SDK 权利且要求替换，依文档完整度另估 **15–40 人日**，无可用协议或替代设备时先验证可行性。

### 继续消除外部依赖

以下是相对应用交付版的独立增量，按选定范围取用。许可谈判与替换实现是备选路径，不能重复计入。

| 更严格的要求 | 增量人日 | 代价与限制 |
| --- | ---: | --- |
| 完整避障功能不再需要原 GPL 后端 | CPU 25–55，FPGA 15–40 | 优先取得现有全部必要权利，若成功仅需约 3–7 人日整理与复测。否则按独立规格重做搜索、优化、轨迹验证、板端接口与失效处理。未含无资料的 RTL 重做 |
| 美术与联调也不使用原 GPL 工具或未授权服务 | 制作 10–25，联调 3–7 | 重建网格生成、导出及参考渲染，补协议路由、断线恢复和异常测试。只交付获授权成品时可排除制作链 |
| 安装和测试不主动引入 GPL 工具，暂允许用户提供 OS | 20–45 | 改用签名版本包和受控构建镜像，替换 Bash/GNU 命令、构建与打包入口，采用 Clang/LLVM、LLD、Ninja 等并核对其实际 sysroot、运行库和 ROS 生成链。普通 Ubuntu 机器上仍有 GPL 系统软件 |
| 完整模拟飞控也不使用 ArduPilot | 50–100 | 另接经逐项审查的飞控与仿真栈，复测参数、坐标、模式、失效保护和日志契约。新测试不能宣称是 ArduPilot 闭环。仅预留接口不产生等价实现 |
| 还要替换实际飞控 | 另加 60–140 起 | 涉及硬件、固件、驱动、标定与安全验证。须先选型，实飞由用户完成，不能用 SITL 替代 |
| 连 LGPL、MPL、EPL、例外覆盖代码及 OS 都排除 | 先 10–20 做可行性验证，再按平台重估 | 现有 Linux/Ubuntu 和 JetPack 基线无法保持。涉及内核、C/C++ 运行库、图形、DDS/跟踪、Qt、数学、媒体和驱动。按多季度平台迁移评估，部分硬件可能没有可行替代 |

若选用不依赖 Qt Quick 3D 的三维路线，保留绘图并独立重做两套规划后端、美术及联调、工具入口和模拟飞控，上述范围合计约 **171–368 人日**。这一假设允许用户提供操作系统及驱动，允许合规的弱互惠库，且不含真实飞控与 SDK 替换。各项集成可能相互影响，宜先以一条最小闭环验证选型。

保留 ArduPilot 兼容性验收就要运行它。把它放进另一个容器、让客户另装、或只分发调用脚本，均不能声称完整验证链已消除这项依赖。

### 如果连弱互惠都不能保留

上述 **10–20 人日**的可行性验证应做一条可运行的试验链，覆盖所选主板的启动与驱动、消息收发、图像显示、编码和安装。通过后才能确定完整预算。下表为替代方案的量级，**不与上表直接相加**。例如全换媒体栈会取代重建 FFmpeg 的工作。

| 约束 | 验证路线 | 初估人日 |
| --- | --- | ---: |
| 自有程序不能依赖 LGPL 的媒体库 | 用独立封装与传输库替代 FFmpeg、PyAV、GStreamer。验证 [OpenH264](https://github.com/cisco/openh264/blob/master/LICENSE)、[JPEG](https://github.com/libjpeg-turbo/libjpeg-turbo/blob/main/LICENSE.md) 及厂商接口，重建 RTSP、录制、抽帧和时基处理。Qt Multimedia 的后端也要处理 | 35–75 |
| 去掉 LGPL 界面依赖 | 取得适用的商业 Qt 包并核对其附带编解码器、WebEngine 及工具。若无法取得，评估 [Dear ImGui](https://github.com/ocornut/imgui/blob/master/LICENSE.txt) 等界面库，复测中文输入、窗口、视频及三维交互 | 商业包集成 5–12，重写 45–90 |
| 去掉 MPL、LGPL、EPL 等库 | 用已审的向量实现或 [OpenBLAS](https://github.com/OpenMathLib/OpenBLAS/blob/develop/LICENSE) 等替代 Eigen 的实际用量，复验数值误差与实时性。重建不含 KDL、跟踪及多余插件的 ROS 闭包，更换受影响的 USB 后端、媒体服务依赖和联调组件 | 40–90 |
| 系统、编译运行库也在范围内 | 不再以 Linux/JetPack 为前提。先筛选带完整驱动许可的硬件和系统，验证 [BSD 系统](https://www.freebsd.org/copyright/freebsd-license/)或商用平台、libc、[LLVM 工具链](https://github.com/llvm/llvm-project/blob/main/llvm/LICENSE.TXT)、ROS 通信和设备接口。每个发行包及第三方驱动仍须核对 | 取决于 BSP 和驱动。没有满足约束的驱动时，须换板或放弃相关功能，现阶段不宜给封顶报价 |

另一种可行的管理目标是**不让互惠义务延伸到自有代码**。若接受已有例外、可替换的共享库及其合规交付，可以省掉上表的大部分平台迁移成本，但对外应准确披露仍在使用的组件。

## 放行标准与复核方法

1. **逐种交付物冻结清单。** 对源码快照、二进制、安装器、容器、UE 包和机载镜像分别生成 SPDX 或 CycloneDX 清单。记录来源、版本、哈希、许可证表达式及所选分支、例外、补丁、链接方式、源码取得方式和未决项。Git 历史会保留旧文件，交付干净快照不需要改写共享历史。避免直接打包 `.venv`、`build`、`install` 或整块开发盘。
2. **复建并检查实际文件。** 在无外部规划器、无 pymavlink 的环境分别构建基础、视频、仿真、测试配置。查 `package.xml`、pip 元数据和实际 wheel 内容，沿 apt 的 Pre-Depends/Depends 递归，另列 OR 与 Recommends。核对目标文件依赖清单、链接命令、`ar t`、`readelf -dW`、加载器解析和运行时 `/proc/<pid>/maps`。对静态库、运行时插件、QML、固件、字体、数据和下载物另查，Windows 补 PE 导入表、运行时 DLL 与最终安装目录。
3. **按行为验收。** 对照旧基线验证协议 CRC、截断和断连、真实与 SITL 日志读取、规划器契约、Odin 与标定算法输出。覆盖无显示、普通主窗、三维、CPU/GPU 编解码、实时 RTSP、录制回放和连续两轮 SITL。对比吞吐、CPU、峰值内存、首帧及端到端延迟、丢帧、时间戳和画面质量。运行库替换后在目标设备复核，不能据本次测试宣布迁移已经完成。
4. **阻断条件。** 交付范围内存在未批准的强互惠实现、授权不明二进制、无法履行的源码义务或缺失的再分发许可时，暂停相应交付物。可以独立放行已核清的部分。把文本、源码和用户替换方式随版本存档，依赖或构建选项变化后重审。

## 本次证据与限制

Ubuntu 24.04.4 amd64，ROS 2 Jazzy，CPython 3.12.3。本机源码审查截止 `e7d4b743`，以下数字用于描述覆盖范围，不代表有相同数量的许可证问题。

| 证据 | 本次覆盖 |
| --- | --- |
| 静态清点 | 1,797 个受控文件，含 792 个 Python 文件、11 个 ROS 包、130 条包依赖、6 份 requirements。另核对 CMake、头文件、启动及安装脚本、QML、UE 与二进制资产 |
| 本机软件包 | 127 个去重的安装、清单、平台及工具候选入口中，118 个已在本机安装。沿已安装的硬依赖及所有已满足的 OR 分支可达 1,491 个包，放开推荐边新增 564 个。加上实际观测的其他依赖后共 2,063 个。多选路径不代表全部必装，包级版权文件也可能包含未用代码或打包工具 |
| 缺项 | 8 项用软件源候选补查，含 Blender、GStreamer、Intel OpenCL、clinfo、vcstool 和 NVENC 开发包等。NVENC 另有本地展开头文件。FPGA 的 `ament_pytest` 声明在本机无对应的 `ros-jazzy-ament-pytest` 候选。未据此断言无法在其他环境构建 |
| 产物 | 44 个 ELF 入口，含项目节点、扩展、SDK 使用方和外部程序，解析到 648 个不同文件，所选入口均无未解析的 `DT_NEEDED`。另核对 28 组导入、媒体及窗口探针和编译依赖文件。3,875 个系统包文件、542 个 wheel 内共享库与本机清单匹配，不能据此证明上游签名或权属。静态链接细节、延迟加载与条件分支仍须供应商资料或目标机补证 |
| 运行 | 31 项遥测、日志与离线主窗测试通过。`test_two_inspections_on_one_station[multi]` 一项通过，连续两轮约 99 秒。以约 0.45 秒间隔只采样该测试进程树。任务、标定、pytest 和 FFmpeg 映射系统 GPL 媒体栈，控制器、外部导航、MAVROS 与模拟飞控未见这套库 |
| 基线 | 本机 `arducopter` 源工作区为 `5390960a`。私有 SITL 栈记录 `2bc538ad`，与审查提交的控制、外部导航、测试构建入口和仿真机型源码无差异，两个运行文件匹配栈内校验清单。仓库提交号不能单独证明外部二进制的构建来源 |

本次未连接飞机、异地地面站或 Windows 工作站，未进行实飞。未重建供应商闭源静态库、UE 引擎和每个系统包，未审签商业协议。上述结果不能替代目标镜像与最终交付文件的放行复核。
