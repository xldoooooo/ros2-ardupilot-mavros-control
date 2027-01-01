<!-- 自动化测试入口、功能闭环归属与环境要求。 -->
# 自动化测试

日常修改按实际影响选择业务闭环或界面专项；共享代码覆盖实际消费者，不自动等同全量。
广泛改变公共执行机制、跨模块重构或明确整体验收时才运行全部测试。
所有命令从仓库根目录执行，不连接飞机；ROS 测试使用 localhost 和隔离 domain。

```bash
# 日常首选：限定本次任务文件，先预览命中规则和执行计划
bash tests/run.sh --files ground_station_core/qt_ui/main_window.py --list
bash tests/run.sh --files ground_station_core/qt_ui/main_window.py

# 整个工作区均属于本次任务时，比较 HEAD（包含暂存、未暂存及未跟踪文件）
bash tests/run.sh --changed HEAD --list
bash tests/run.sh

# 验证已提交改动：基线之后的差异也会计入
bash tests/run.sh --changed HEAD~1

# 自由飞行预览及 waypoint-gui 需构建轨迹库和地面闭环回放，地面站安装包含此步骤
bash scripts/ground/build_free_flight.sh

# 单个文件或用例沿用统一环境，不附带业务组和 C++
bash tests/run.sh --tests tests/waypoints/test_waypoint_panel.py

# BIN 测试只需本地合成数据，首次运行用 g++ 构建 C++17 索引器
bash tests/run.sh --tests tests/visual_simulation/test_dataflash.py

# 显式大文件验收。约 13 GB 峰值内存和 4.30 GB 临时文件，按实际磁盘预检，结束自动释放
.venv/bin/python -B tests/visual_simulation/dataflash_limits.py

# 使用 Jazzy 的 libmavconn 测试隔离遥测。首次运行按需编译，TCP 仅使用本机临时端口
bash tests/run.sh --tests tests/visual_simulation/test_mavlink_io.py tests/flight/test_priority_parameter_reads.py

# Odin 驱动退出回放，需本机 ROS 2 和驱动构建依赖。临时编译替换 USB 探测和 SDK 的驱动
bash tests/run.sh --tests tests/runtime/replay_odin_shutdown.py

# 原窗口真实隔离 SITL，两轮定时和两轮视觉巡检。先构建匹配的 Jazzy 隔离栈，准备 ArduCopter 和默认参数
# 视觉组还需 OpenCV。需要 FFmpeg、MediaMTX、pyftpdlib、websockets、PySide6，仅使用临时回环 WS/RTSP/FTP
bash tests/run.sh --tests tests/runtime/replay_station_inspection.py

# 独立的隔离 SITL 八场景专项，须匹配原生规划构建，逐例运行并核验归档
.venv/bin/python -B tests/flight/sitl_avoidance_scenarios.py --scenario all

# 显式选择一个或多个闭环
bash tests/run.sh --group video
bash tests/run.sh --group flight waypoints
bash tests/run.sh --group gui

# 功能组内只运行轻量检查，或只运行真实 ROS/媒体等集成检查
bash tests/run.sh --group correction --level unit
bash tests/run.sh --group waypoints --level integration

# pytest 选项放在 -- 后；C++ 检查仍按所选闭环执行
bash tests/run.sh --group upstream -- -x

# 跨模块重构或整体验收时明确执行全量
bash tests/run.sh --all
```

全量测试中的[巡检媒体](visual_simulation/test_inspection_media.py)和[多相机媒体](visual_simulation/test_rig_media.py)会直接调用 `unshare` 建立独立网络。请在允许普通用户创建私有命名空间的开发环境运行。若桌面会话写入 `uid_map` 被拒，可单独用上面的双轮巡检验证原窗口。[隔离仿真授权](../docs/ground-station-deployment.md#隔离仿真授权)只适用于项目启动器，不向通用测试进程授权。

巡线检测和几何测试使用离线图像或解析样例。执行器以私有进程和虚构 ROS 端点验证没有相机、图像故障、校准交接和接管退出。运行 `bash tests/run.sh --group waypoints flight` 包含 C++ 参考测试。[实拍回放](../docs/line-detection.md)与[翻新机隔离台架](../docs/line-bench.md)分开执行，自动化回归不打开实机设备。运行 `bash tests/run.sh --group visual_simulation` 验证压缩帧复放、配对判据、换基与工作台。完整的[巡线闭环和故障批次](../visual_simulation/line/README.md)由平台在开发机单独执行。

| 组 | 功能闭环 | 包含的检查 |
| --- | --- | --- |
| `runtime` | 启动 → 环境连接/切换 → 清理退出 | 自举、进程、环境通讯、部署入口、Qt 连接/退出 |
| `flight` | 权限/就绪 → 命令 → 权威状态/恢复 | ROS 客户端、参数读取、遥测、热重启、飞行门控、DOB C++ |
| `waypoints` | 导入/编辑 → 预览/上传 → 到点进度/终态 | CSV、Qt 航点、ROS 传输、RViz、导航/参考/到点 C++、原生避障桥 |
| `upstream` | WebSocket 指令 → GUI/任务编排 → 状态回传 | 协议、映射、通讯、巡检/返航/入库、上位机面板 |
| `video` | 配置/采集 → 推流/录像/抓拍 → 回执/关闭 | 独立进程/面板、ROS 视频、飞行事件联动、视频部署 |
| `correction` | 采样 → 几何/滑窗 → CAS 应用 → 面板/释放 | 相机、Tag 方向、同步、估计、窗口、节点事务、生产 C++ extnav 等价、包级回归 |
| `ui` | 界面基础状态与呈现 | Qt 平台、日志、窗口、刷新行为 |
| `visual_simulation` | 独立下视实验平台 | 场景、投影、真值与时钟、观测、记录、指标、工作台和隔离检查。完整飞行实验另见[平台说明](../visual_simulation/README.md) |

各业务组保持完整闭环，另有以下可与业务组取并集的专项。混合选择时用例去重：

| 专项 | 范围 |
| --- | --- |
| `waypoint-gui` | 航点面板编辑、预览交互、执行状态和后端按钮门控 |
| `ground-gui` | ground_station 主窗口、启动参数、连接恢复、手动/上位机起飞门控、倒计时和工具页切换 |
| `gui` | `ground-gui` 加摄像头、文件管理、Tag 修正独立窗口；保留相关模态/本机 HTTP 交互 |
| `configuration` | Python、Shell 与 Odin C++ 档案选择、设备身份与主机设置契约 |
| `shared-camera` | 巡线与校准的共享采集、掉线重连及像素一致性 |
| `camera-entrypoints` | 校准、巡线、下视录像与手工录像在旧安装干扰下使用的源码和原生扩展，需本树 `correction_native` |
| `line-samples` | 巡线几何、视觉进程、合成 JPEG 及[跨语言时序](waypoints/test_line_timeline.py)。集成层用 g++ 链接本树已构建的 `libdob_controller.a`。改动 `support/line_geometry.py` 时同时选择 `shared-camera` |
| `route-upload` | 航线读取、真实校准服务缓存和磁盘回读、生成航点请求 |
| `odometry-chain` | 合成里程计经原生采集、生产 extnav、机载节点与虚构 FCU 回读，另核对[自动校准停止归属](test_calibration_ownership.py)。需构建 `correction_native`、`extnav_bridge`、`onboard_control`。非单元层联选 `flight` 和 `correction` 或直接改动机载主节点、导航等链路源码时自动包含。显式单跑各业务组不增加依赖 |
| `inspection-media` | 地面事件和巡检结果投影、串行两轮照片与录像交付 |
| `flight-protocol` | 独立版本、源码消息/服务、实际生成类型、地面枚举和机载运行回读 |
| `waypoint-methods` | 机载短航段、巡线的四种生成器与两种跟踪器、寻码参考的实际执行 |

界面专项不附带控制 C++、原生避障桥、推流/转码或修正算法回归。ROS 客户端、消息、算法、
进程生命周期发生变化时，仍须选择相应业务组及集成层，不能用界面专项替代。

`support/` 保存共享 Qt 替身、DDS 节点 fixture 与 extnav 进程助手，不包含测试。大型 Qt 用例按上述闭环拆开，
不能再通过导入某个 `test_*.py` 来复用替身，否则可能重复收集或产生跨组依赖。

窗口测试统一使用 ground_station。[Qt 替身](support/qt.py)隔离各用例的启动偏好。
离屏外观对照固定日志时间，使用相同主机、字体、PySide6 和逻辑缩放。分两次运行比较十条 `STATION` 的尺寸、控件数量、布局和像素摘要。

```bash
QT_SCALE_FACTOR=1 PYTHONHASHSEED=0 bash tests/run.sh --tests tests/ui/replay_station_appearance.py -- -s
bash tests/run.sh --group gui upstream
```

## 数字孪生

`bash tests/run.sh --group ground-gui visual_simulation` 覆盖无 UE 的原窗、样本失效、机型与布局、回放、配准、视频对照和独立航次比较。重建 UE 后按[安装说明](../docs/digital-twin-usage.md)和[实测记录](../docs/digital-twin-acceptance.md)单独复核。普通 pytest 不启动 UE 或飞行。

[twin_acceptance.py](visual_simulation/twin_acceptance.py) 会在**隔离 SITL** 内实际提交起飞、两点航线和降落。仅在开发机使用。它核对唯一来源、独立回环、域 231、无上位机、关闭现场媒体和模拟飞控预检。需要已构建隔离栈、psutil、硬件图形桌面和已安装的观察程序。Qt 测试窗口默认离屏，UE 窗口实际显示。先核对[磁盘预算](../visual_simulation/storage.md)，每轮选未使用的输出名。

```bash
runner=tests/visual_simulation/twin_acceptance.py
out=visual_simulation/local/twin-check-$(date +%s)
export VISUAL_SIM_TWIN_NO_SHOTS=1
.venv/bin/python -B "$runner" --output "$out" --backend none --case cycle --hold 3 --present --pixels
.venv/bin/python -B "$runner" --output "$out" --verify
```

- `--case off` 是关闭组，省略 `--present --pixels`。`on` 打开观察。`cycle` 从未连接预览进入隔离会话并在待机、飞行、落地分别重开。`fault` 仅对已核验的本轮观察 PID 做慢读、恢复和强制退出测试。结果应核对原票终态、租约、心跳、跟踪样本、收尾与异常计数。
- `--backend opencv|egl|ue` 可加 `--record` 逐帧核验共享录像。指定 `--rig 04` 和匹配场地可检查 EGL 或 UE 的三路装配。原片验收须明确用途、预估写入和回收条件，按实际预留结果决定是否启动。记录保留期间可用 `--verify` 只读重算。
- `report.json` 汇总测量，`profile.jsonl` 留存进程树及 GPU 采样，`evidence.json` 保留阶段、窗口、时钟和回执。需同时检查 `warnings` 和呈现缺测说明。X11 缺 Present 事件时，可按本轮 PID 读取 XComposite 计数条。区分[窗口像素与真值](visual_simulation/x11_present.py)、UE 视口、科研曝光、物理屏幕扫描和离线图片回放。

## 改动影响规则

尚未修复的缺陷在各组的 `replay_*.py` 中保留独立断言，显式运行
`bash tests/run.sh --tests tests/*/replay_*.py -- -ra --tb=short` 可看失败及正常对照。
涉及 ROS 的回放按[隔离说明](../docs/legacy-replays.md)在私有网络运行。
常规目录收集和 `--all` 不含这些文件。`--files` 或 `--changed` 直接命中回放文件时，
执行器另起一次 pytest，任何一项失败都会返回非零。对应修复验收时将用例迁入常规 `test_*.py`。

[轨迹和 DOB 对照](flight/replay_tracking.py)单元层编译合成模型，集成层用私有 ROS 验证地图重定位和悬停接管。改动 `tests/support/tracking_profile.cpp` 单独选中这份回放。

[融合判稳](flight/test_calibration_fusion.py)与[巡线闭环](flight/test_line_executor.py)保留在常规组。用 `-s` 查看输入年龄、姿态间隔、超期数和关键回执。定位、驱动、巡线和轨迹的复现组合见[隔离对照](../docs/legacy-replays.md#定位巡线和轨迹对照)，替身 SDK 和理想点质量均有验证边界。

`impact.py` 统一维护 `RULES`、专项清单和显式回放输入 `REPLAY_INPUTS`。`run.py` 负责选择与执行，命中多条常规规则时取并集。

- 航点面板选择 `waypoint-gui`；主窗口、操作面板及状态投影选择 `ground-gui`。
- 共享主题、控件、阴影、窗口装饰及 Qt 替身选择 `gui`；CSV、协议等契约选择实际消费业务组。
- 普通航点示例 `waypoints-example.csv` 选择 `waypoints`。带 Tag 的 `route-with-tags.csv` 还选择 `correction`，覆盖真实服务保存和回读。上传逻辑另覆盖 `flight`。
- Odin 驱动触发运行、飞行和修正；导航切换与独立避障入口触发运行、飞行和航点。
- 修改机载主节点会触发飞行、航点和视频，因为它发布视频事件；不触发独立 Tag 修正。
- 配置按控制、导航、相机、修正及主机设置等实际消费者选择，不再把整个 `config/` 映射到全量。
- 接口、环境和部署共用代码按实际消费方联动；修改某个测试文件仅执行该文件，再与产品影响范围合并。
- 组内共享夹具/辅助代码和删除的用例仍选择所属业务组；全局共享夹具覆盖全部业务组。
- 修改映射数据只执行选择器自检，并与本次产品修改的范围合并；修改测试构建入口只执行其隔离调用检查。
- `--all` 或按路径命中 [架构清点目录](architecture_audit.py) 的源码时，先运行[边界检查](test_architecture_boundaries.py)。检查已跟踪模块的显式依赖环、业务到窗口或 ROS 节点的反向依赖及跨对象写入。新增模块请先加入索引。静态结果还要结合单独进程的导入检查与事件回放判断。
- 执行器、全局夹具和测试环境变化仍触发全部业务组；明确全量还包含测试系统自身检查。
- Markdown、文档与任务记录不触发回归。未知代码路径会报错并要求补充映射或显式选择，
  不会静默漏测，也不会自动扩大为全量。
- Git 重命名按旧路径删除和新路径增加处理。默认 `HEAD` 不包含已提交且工作区干净的修改，
  此时必须指定提交前的基线。

预览显示选择来源及逐文件命中规则，不导入或收集未选范围。映射粒度为文件；同一文件增加新的
跨模块调用时，需同步补充消费方，不能仅凭旧映射判断影响。新增独立界面用例时同步维护专项清单。
选择器自检核对实际已跟踪源码/配置和专项目标是否有效；影响边界变化时更新必要边界用例。
现有 `dev/` 示例不属于产品闭环，不自动执行；变更这些代码时应使用该示例自身的测试入口。
FPGA 模块保留独立的 `bash fpga_avoidance/test.sh`；修改该目录时统一入口会提示此命令，
不会把可拆卸模块导入默认产品组。

## 环境与结果边界

`run.sh` 使用项目 `.venv`，加载 Jazzy、可用的原生规划器 overlay 和本仓库 overlay；不会构建、部署、
重启服务或操作实机。接口/C++ 修改后先构建相关产物，测试范围仍按实际影响选择：

```bash
bash tests/build_native.sh --packages correction_native --list
bash tests/build_native.sh --packages correction_interfaces correction_native onboard_control extnav_bridge
bash tests/run.sh --files src/correction_native/src/odometry.cpp

# 接口变化需显式包含全部消费者；完整构建仍可不带参数执行
bash tests/build_native.sh
```

构建入口使用全部本机 CPU，明确设置 `BUILD_TESTING=ON`，不启动服务。`--packages` 构建指定包及
本仓库依赖，不自动重建下游消费者；修改消息接口时必须带上其消费者，或执行完整构建。
只有构建 `avoidance_bridge` 才要求独立规划器 overlay，位置由 `AVOIDANCE_WORKSPACE` 指定，
缺省为同级 `dyn_small_obs_avoidance-ros2`。只构建 `extnav_bridge` 时同时构建所需修正接口。
包内 Python 测试使用 `ament_cmake_pytest`，机载依赖安装与检查入口已包含此依赖。
extnav 专用产物安装在 `build/test-extnav/install/`，不会替换生产外部桥。
也可用 `EXTNAV_CPP_EXECUTABLE` 显式选择对照产物。

选择 `flight`/`waypoints` 时执行已有 `build/onboard_control` 内对应 CTest；缺少构建产物会失败，
还会核对所选套件全部注册，不能把旧构建只跑部分测试当作完整通过。入口不会自动判定源码与
二进制是否一致，不能把旧二进制通过当成新源码验证通过。`waypoints` 的集成层分别执行
identity/extnav 两种桥模式、后端切换及三入口参数回读；这些也注册为包内 CTest。
`correction` 同时执行包内 Python 回归；生产 C++ 等价测试缺产物会明确失败，不再默认跳过。

`--level all` 为默认完整检查；`unit` 执行纯逻辑、Qt 替身与纯 C++，`integration` 执行标记的
真实 ROS/媒体/网络、模态倒计时或进程生命周期测试。新增真实外部交互用例应添加 `pytest.mark.integration`。
层级选择使用 pytest 的 `-m`，自定义标记表达式请在默认 `all` 层级使用。
`unit` 仍包含所选业务组的纯 C++；只需界面或某个 Python 用例时使用专项或 `--tests`。
层级标记在收集后过滤，所选文件的导入依赖仍需可用。测试系统自检始终完整执行，不应用产品的 pytest 过滤选项。

测试进程清理仅扫描本 pytest 的后代；启动偏好、通知队列和媒体配置使用临时目录。
媒体后台轮询默认隔离，真实 HTTP 用例使用临时本机服务，不读取现场媒体状态。

优先用 `--tests` 执行单个目录或用例。直接调用 pytest 时需自行 source ROS 与本地 overlay：

```bash
QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest -q tests/waypoints/test_waypoint_io.py
```

直接 `pytest tests` 是显式全量 Python 测试，不附带 C++/包内测试；推荐使用上述统一入口。
测试失败不会被吞掉；pytest 的 skip 仍会如实显示，不能当作通过。
