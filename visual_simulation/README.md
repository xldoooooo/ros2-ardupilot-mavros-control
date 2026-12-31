# 综合仿真与下视闭环评测

运行 `.venv/bin/python -m visual_simulation workbench` 打开[综合仿真工作台](workbench/README.md#四种模式)。默认选中快速仿真，可按任务切换到高保真仿真、场景探索或后台实验。选择模式后先预检，再显式启动。

**无图直线飞行**按[手动说明](station.md#在原窗口启动)准备隔离构建，用 `bash scripts/ground/start_ground_station.sh --isolated-simulation` 在原窗口启动。首次默认无图定时校准，保留 FDM、Odin、飞控与命令时间线，校准点由机载端等待 5 秒。命令行在同一窗口启动可用 `.venv/bin/python -m visual_simulation station --experiment timed --no-watch`。

**[十点巡检与无界面批处理](integration.md)** 支持隔离 ground_station 手动飞行、只读三维工作台、本机 02/03 自动巡检、共享下视、原生避障、故障注入及中断续跑。直接运行 `.venv/bin/python -m visual_simulation station` 进入 ground_station 待命。首次飞行先按下文构建。

**[工业厂房和草莓工厂](factory/README.md)** 内置参数化叶丛、分层补光与四旋翼。先用 `.venv/bin/python -m visual_simulation.factory.dynamics --build` 构建可选的 C++17 植株求解器，再用 `.venv/bin/python -m visual_simulation workbench --scene strawberry_fuyang` 打开。三维机体视角可点「演示」和「气流」。运行无需 Blender。见[动态建模与复测](realism.md)和[二期验收](phase2-results.md)。

**[双厂全场巡检](multihall.md)** 使用可编辑的五廊布局和 04 三相机装配。支持后台派发、逐层双侧抓拍、连续换廊、返程归档和离线核账。旧单廊十点仍单独保留。[维护与复核](platform-results.md)列出共用配置、单处修改示例、复跑结果和已知边界。

**[UE 5.9 草莓工厂](ue/README.md)** 可独立回放富阳与建德动态场景，也可由工作台发送状态。提供 Windows DX12 渲染、双机复跑及[多实例科研相机](cameras/README.md)核验方法。UE 为可选项，原有 Qt、EGL、OpenCV 与无显示入口继续可用。

在开发机编辑平面地面、预览虚拟相机，可选已知轨迹、实飞日志或本机 ArduPilot SITL 生成记录。闭环使用项目航点策略、MAVROS、机载 PD+DOB、生产 extnav 桥和 Tag 校准服务。黑线在直线策略下只参与成像和标注，也可用于[巡线对照](line/README.md)。

**[飞到第三个 Tag 和实飞回放](examples.md)**。在「场景 → 13.22 米 · 飞到第三个 Tag」选择不校准、仅首码、逐码或无注入误差对照。镜头默认去畸变，角点残差设为 0.25 px，可在「实验设置」改为 0 或切回原始镜头。用「回放 → 本机示例」查看已生成记录，或在编辑状态导入本机飞控 BIN。

**最快的入口**是在仓库根目录运行工作台。选择 `broken` 看三段胶带，或选 `standard` 检查 Tag 方向。预览、编辑、历史回放均可离线进行。

```bash
.venv/bin/python -m visual_simulation workbench --scene standard --camera refresh
```

[工作台操作](workbench/README.md) · [航点自动寻码实验](search/README.md) · [巡线对照](line/README.md) · [几何与相机](geometry.md) · [现场素材和重建](field/README.md) · [时间、坐标与算法接入](contract.md) · [实测、对照图与局限](validation.md)

![工作台回放标准场景，联动显示轨迹、相机与校准阶段](evidence/phases.png)

## 按需安装

- **仅核心**。本机为 Ubuntu 24.04、Python 3.12。使用系统 NumPy、PyYAML 和带 ArUco 的 OpenCV 4.6，可安装 `python3-venv python3-numpy python3-yaml python3-opencv`。仓库没有环境时用 `python3 -m venv --system-site-packages .venv`。核心不会导入 ROS、Qt、PyAV 或 MAVLink。
- **界面与实拍视频**。执行 `.venv/bin/python -m pip install -r requirements-gui.txt` 安装[依赖](../requirements-gui.txt)。保留系统 OpenCV，以便与生产扩展共用 ABI。对照图另用 `python3-matplotlib fonts-noto-cjk`，缺少时仍导出 JSON 和 CSV。
- **离线 BIN**。用支持 C++17 的 `g++` 执行 `.venv/bin/python -m visual_simulation.flight_log.build`。地面站安装器会执行这一步。读取和[回放](examples.md#从本机飞控日志生成轨迹和画面)不需要 pymavlink，接口和错误处理见[读取器](flight_log/README.md)。
- **隔离 SITL 遥测**。`build_sitl.sh` 使用 Jazzy 的 `ros-jazzy-libmavconn`、`python3-dev` 和 `pybind11-dev` 编译[遥测桥](mavlink_io/README.md)。仅更新遥测桥时执行 `.venv/bin/python -m visual_simulation.mavlink_io.build`。
- [EGL 显卡直通](egl/README.md#三路纹理直通录像)与 [UE Vulkan 直通](ue/nvenc/README.md)共用 NVENC，保留共享下视、同刻抓拍和逐帧索引。UE 需重编 Linux 运行包，旧包只支持 JPEG。
- **可选依赖**。主机采样需 `python3-psutil`。无显示工厂双相机需 `g++ python3-dev libegl-dev libgl-dev pybind11-dev` 及支持 EGL 设备的驱动，执行 `bash visual_simulation/egl/build.sh`，同时构建 CPU 植株求解器。三维录像导出使用 `ffmpeg` 和 libx264，可选择 NVENC。只有离线建模和 Cycles 参考图需要 Blender。详见[成像路径](rendering.md)。
- **闭环构建**。按[开发机依赖](../docs/ground-station-deployment.md)准备 ROS 2 Jazzy、MAVROS、GeographicLib、colcon 及[校准服务的原生依赖](../correction_service/README.md)。安装 `util-linux iproute2`，按[隔离仿真授权](../docs/ground-station-deployment.md#隔离仿真授权)确认启动器能创建用户、网络、挂载、IPC、PID 命名空间。可用 `ARDUPILOT_ROOT` 指向[仅含模拟器和默认参数的目录](../docs/ground-station-deployment.md#媒体与本地仿真)，默认查找同级 `../ardupilot`。后台闭环无需地面站、媒体服务或设备连接。
- **三维观察**。可选 ROS Jazzy RViz2、`tf2_ros` 和 `visualization_msgs`，只读取记录，在独立图中发布 `visual_world` 下的两套机体 TF 和 Marker。缺少显示会话或 RViz2 时可继续用二维视图。

## 无窗口样例

命令中的输出目录应为新目录。`run` 不指定输出时打印自动生成的记录路径。`sample` 按真值轨迹产生图像、模拟 Odin、未修正本地坐标和参考，EKF、校准和控制结果留空。

```bash
v=visual_simulation
d=$v/local/demo
.venv/bin/python -m visual_simulation batch "$v/experiments/offline.yaml" --output "$d"
.venv/bin/python -m visual_simulation replay --record "$d/broken" --output "$d/brightness.jsonl"
.venv/bin/python -m visual_simulation metrics --record "$d/broken"
.venv/bin/python -m visual_simulation export --record "$d/broken" --output "$d/export"
.venv/bin/python -m visual_simulation variants --scene broken --coverage 0.55 --length 0.1 2 --gap 0.1 1 --seed 7 8 9 --output "$d/variants"
.venv/bin/python -m visual_simulation workbench --record "$d/broken"
```

[公开计划](experiments/offline.yaml)用同样的 13 m 往返、种子和偏差对比三段、空线、连续线，再演示周期漂移、可选指标、两种镜头和仅算法侧焦距不同的情形。`--scene`、`--camera`、`--experiment` 均接受内置名或 YAML 文件。场景和标定在记录中另存有效快照。使用 [example.py](example.py) 接入外部观测时，在「回放」菜单打开生成的结果文件。

| 场景 | 布置 |
| --- | --- |
| [fuyang](scenes/fuyang.yaml) | 合成四层十点通道，[巡检 CSV](scenes/fuyang.csv)、独立物理码和算法表、云台目标 |
| [aisle](scenes/aisle.yaml) | 4 m 点云与原生规划用例，见[避障批次](experiments/avoidance.yaml) |
| [standard](scenes/standard.yaml) | 0、3、6 m 三码往返，航点依次开启 FIRST、NEXT、NEXT、FIRST、NEXT |
| [broken](scenes/broken.yaml) | 13 m，仅有 [0.4, 1.2]、[4, 4.15]、[7.2, 11.6] m 三段，无 Tag |
| [tags](scenes/tags.yaml) | 纯 Tag，中心位于 0、5.06、13.22 m |
| [tag13](scenes/tag13.yaml) | 0.90 m 高度，起飞、单程途经三个 Tag、在末点降落，配套[四组计划](experiments/tag13.yaml) |
| [mixed](scenes/mixed.yaml) | 同一长航线，含黑线、断口、弯曲和局部遮挡 |
| [field](scenes/field.yaml)、[field-original](scenes/field-original.yaml) | 分层编辑和实拍原貌，先运行 `.venv/bin/python -m visual_simulation.field` |
| [field-short-gap](scenes/field-short-gap.yaml) | 人工延长胶带得到 1.60 m 末端缺线，供对照录像估算的 2.30 m |

## 本机隔离闭环

`build_sitl.sh` 从指定提交提取原有依赖，调用项目构建入口并生成独立前缀。默认取 HEAD，构建成功后更新 `local/stack`。变更被测生产代码后重新构建。可用 `VISUAL_SIM_STACK` 指向已构建且源码与二进制一致的副本。运行期独立于测试脚本。

实验默认关闭自动寻码。需要在虚拟场地测试时，选 `correction: single` 或 `multi`、`tag_search: true`，按场地显式给出 `search_forward_clearance_m`。支持 `straight`、`line` 和模拟 CHECK_LINE 应答的 `hover_on_obstacle`。生成器和跟踪器默认沿用梯形及轨迹 PD+DOB，实验可在 [YAML 计划](search/README.md)内选择。仅分段对照需加编译选项。

```bash
bash visual_simulation/build_sitl.sh
v=visual_simulation
d=$v/local/research
.venv/bin/python -m visual_simulation run --mode sitl --scene standard --camera refresh --experiment single --seed 42 --output "$d/first"
.venv/bin/python -m visual_simulation truth-study --record "$d/first" --output "$d/first/study.json"
.venv/bin/python -m visual_simulation workbench --record "$d/first"
.venv/bin/python -m visual_simulation rviz --record "$d/first"
```

每次启动一个新 SITL、空滑窗和新 Odin 会话。开飞前核实仅有回环、无默认路由、ROS domain 231 与 LOCALHOST、飞控进程和 TCP 5760 / 5762 两端、已连接 UDP、媒体及上位机通道、EKF 定位源、初始修正和安装角。机载参数 `simulation_calibration` 必须与本轮配置一致，定时校准读回 `true`，视觉校准或关闭校准读回 `false`。任一关键检查失败会结束本次仿真，不能回退到设备。Ctrl+C 或工作台「停止」会请求隔离进程收尾。原窗口和后台实验使用同一隔离启动器。

```bash
v=visual_simulation
d=$v/local/research
.venv/bin/python -m visual_simulation batch "$v/experiments/baselines.yaml" --output "$d/baselines"
.venv/bin/python -m visual_simulation batch "$v/experiments/path-follow.yaml" --output "$d/path-follow" --jobs 1
.venv/bin/python -m visual_simulation.path_follow "$d/path-follow"
.venv/bin/python -m visual_simulation batch "$v/experiments/axes.yaml" --output "$d/axes"
.venv/bin/python -m visual_simulation batch "$v/experiments/faults.yaml" --output "$d/faults"
.venv/bin/python -m visual_simulation batch "$v/experiments/timing.yaml" --output "$d/timing"
.venv/bin/python -m visual_simulation export --record "$d/timing/late-and-skewed" --output "$d/pairs"
.venv/bin/python -m visual_simulation.field
.venv/bin/python -m visual_simulation batch "$v/experiments/routes.yaml" --output "$d/routes"
.venv/bin/python -m visual_simulation compare "$d"/baselines/{straight,single,multi,zero} --output "$d/accuracy"
.venv/bin/python -m visual_simulation compare "$d"/baselines/{hold,single,shoved,shoved-hold} --output "$d/response"
```

- [基线](experiments/baselines.yaml)含零偏、横向和沿向偏差、正负航向、组合、重复保持及独立侧向受力。[轴向](experiments/axes.yaml)另有原地转向、升高、错误表值、不同首点和慢融合。[故障](experiments/faults.yaml)按实际终态、拒绝原因与指定证据判定。`status=failed` 与 `passed=true` 同时出现表示观测到预期保护。
- [运动保护对照](experiments/motion-guard.yaml)将下述 8 个场景分别以 `motion_guard` 的 `monitor`（默认）、`'off'`、`enforce` 跑一遍。[短时异常](experiments/motion-guard-short.yaml)另测正式启用下的 80 ms 冻结，以及冻结 0.8 s 后在 4 s 内平滑消除 XYZ 偏差。平滑恢复只修正位置，速度仍使用实时观测。
  - 经 `bash visual_simulation/build_sitl.sh` 重建后，运行 `.venv/bin/python -B -m visual_simulation batch visual_simulation/experiments/motion-guard.yaml --jobs 1`。短时场景替换计划文件名。用 `.venv/bin/python -B -m visual_simulation.path_follow 批次目录` 只读分析。
  - `guard.verified` 核对锁定值、控制采样和启用时的制动执行。正常场景检查 `false_suspects`、`false_triggers` 与 `along_track_brakes`。异常时分开看首次触发、实际制动、正向指令持续时间、FDM 真值前移和最终恢复时间。路径跟随的固有限速和停滞制动在关闭与监测时仍有效。
- [路径跟随对照](experiments/path-follow.yaml)在 13 m 连续黑线上分别跑直线和巡线，每组仅切换默认梯形参考与 `generator: path_follow`，共用 `tracker: trajectory_pd_dob`。正常组不注入扰动，冻结组在向第二点飞行 5 秒后固定 Odin 位姿、速度和角速度 3 秒，继续更新时戳。[只读分析](path_follow.py)接受单次记录或批次目录，逐行输出 JSON。沿程取两航点水平连线方向，横偏取真值到该直线的距离。比较全航段、冻结和恢复至任务终态的 FDM 实速与加速度、控制器加速度及参考超前距离。冻结三等分的速度增量和控制加速度均值可区分瞬间峰值与持续加速。到点用时从第二航点指令开始计算。
  - 冻结解除的原始位置跳变会使巡线基准失效。该组分别检查保护原因、仅到达首点和落地停桨。`after_abort` 单列任务中止到降落指令间的运动，`abort_to_record_end` 统计从中止到记录结束的真值最高水平速度和越界距离。预期中止仍保留失败终态，未确认落地时分析返回非零退出码。
  - 任务完成只说明到点判定通过。务必同时检查冻结窗口 `freeze`、恢复窗口 `recovery`、越过终点距离 `overshoot_m` 和落地证据 `landed`。
- [时间配对](experiments/timing.yaml)在 400 ms 交付延迟下只改变相机时钟。第二例复现实测风险，即使服务接受样本，曝光与 raw 仍可能相差约 350 ms。可在导出的 `synchronization.csv` 核对。
- [航线](experiments/routes.yaml)覆盖长缺线、重获、全程无黑线、真实纹理成败及[复合扰动](experiments/stress.yaml)。批处理逐项写入 `batch.json`。续跑时使用原计划、相同 `--output` 和 `--resume`。保留所有原记录，未完成案例自动写入新目录 `.attempt-N`，以批次清单中的 `record` 为准。
- `compare` 以首条记录为参照。用同一命令纳入全部重复记录才能计入其波动。数值、图表和完整阶段指标见 `comparison.csv`、`comparison.json` 和 PNG。实验保存原始时间戳、输出、事件、配置、哈希和 `manifest.json` 中的 `reproduce` 命令。本地原片、纹理、构建和记录均不提交。

## 维护和验证

[场景](scene.py)、[投影](camera.py)、[传感器](sensors.py)、[记录](recording.py)、[指标](metrics.py)可独立使用。硬件适配在 [sitl](sitl/)，展示在 [workbench](workbench/)，[扩展示例](extensions.py)可单独开启。回归使用[项目入口](../tests/README.md)，飞行研究用上面的实验命令。下例先载入上文独立构建的接口和原生库。

```bash
source /opt/ros/jazzy/setup.bash
source visual_simulation/local/stack/install/local_setup.bash
export EXTNAV_CPP_EXECUTABLE="$PWD/visual_simulation/local/stack/build/test-extnav/install/extnav_bridge/lib/extnav_bridge/extnav_to_vision_pose_native"
bash tests/run.sh --group visual_simulation
bash tests/run.sh --files visual_simulation/sitl/mission.py correction_service/correction_service/node.py tests/impact.py
```

原窗口的[双轮巡检与八场景专项](../tests/README.md)需单独运行。只做直线、定时和视觉巡检时无须规划器。测试圆柱场景前按[说明](station.md#圆柱演示与执行路径)构建原生规划桥。使用同版源码、接口和隔离栈，结果只适用于本机仿真。
