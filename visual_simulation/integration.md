# 巡检飞行仿真

在开发机用一套 ArduCopter SITL、MAVROS、模拟 Odin、生产校准与机载控制执行任务。可以只启动后台实验，也可以由 ground_station 手动控制，另开工作台观察。输出都在本机。原有[轻量工作流](../docs/simulation-workflow.md)仍由原按钮单击启动。

## 后台跑一轮

按[依赖](README.md#按需安装)准备项目 .venv、Jazzy 和同级 ArduPilot。隔离闭环使用 [requirements-gui-core.txt](../requirements-gui-core.txt)，旧轻量链和原链路回归另需 [requirements-gui.txt](../requirements-gui.txt) 中的 MAVProxy 与 future。Linux 需核对[隔离仿真授权](../docs/ground-station-deployment.md#隔离仿真授权)。有 Git 时默认构建 HEAD 或指定提交，验证本地改动时传 `--source`，无 Git 的部署目录默认按本机源码构建。运行器从当前工作目录加载 `visual_simulation`，控制器和 ROS 消息从已核对的隔离栈加载。在仓库根目录执行，首次使用空的批次路径。

```bash
v=visual_simulation
d="$v/local/check-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$d"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$v/experiments/preview-matrix.yaml" --output "$d/images"
bash visual_simulation/build_sitl.sh
.venv/bin/python -B -m visual_simulation.sitl.versions
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$v/inspection_media/short.yaml" --output "$d/short"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$v/inspection_media/batch.yaml" --output "$d/paired"
.venv/bin/python -m visual_simulation.inspection_media "$d/paired"/round-{one,two}
```

第一条批次只测固定姿态曝光。后两条各自启动隔离飞控和本机 WebSocket，执行 02/03、起飞、到点抓拍、校准、降落与媒体交付。十点批次约需七分钟。该计划每轮使用新进程和独立媒体目录，不复用 03 UUID。若要在同一套飞控、定位、校准服务与上位机连接上连续运行，改用 [resident.yaml](inspection_media/resident.yaml) 或 [recovery.yaml](inspection_media/recovery.yaml)，详细操作见[综合验收](phase2-results.md)。要转入后台可用 `nohup env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$v/experiments/inspection.yaml" --output "$d/manual" >"$d/manual.log" 2>&1 </dev/null &`。正式验收、控制抖动与成像性能对照均保持独占。日常回归可在同一批次内并行。

| 目的 | 计划或入口 |
| --- | --- |
| 轻量直线、原场景、13.22 m、遮挡、丢帧及频率档 | [隔离基线](baseline.md) |
| 十点、关闭校准、仅首码、逐码、固定偏差、首码遮挡 | [inspection.yaml](experiments/inspection.yaml)，直线自动驱动，不启用媒体 |
| 共享采集、录像、自动寻码、巡线重获 | [共享验证](shared.md)，含七个独立故障 |
| 按航点、事件、源时刻扰动，独立验证报戳和传输延迟 | [interruptions.yaml](experiments/interruptions.yaml) |
| 巡检拒绝、接管、传感器/照片失败、寻码期间不重拍 | [协议、抓拍、成品及复核](inspection_media/README.md) |
| 原生点云绕柱、遇障等待、移除后恢复、封堵保护 | [avoidance.yaml](experiments/avoidance.yaml)，先按下文构建 |
| 常驻多轮、双路成像和大批次 | [后台计划与报告](phase2-results.md)、[建模与布局](factory/README.md) |
| 单机结果与保真度边界 | [验收与实测](integration-results.md)、[三维性能](rendering.md) |

### 批次与证据

[工作台](workbench/README.md#四种模式)的后台实验与下面的命令复用同一入口。批次预检不启动飞控或创建实验记录，省略 `--preflight` 才执行实验。样例不需要显示、ROS 和 UE。闭环案例额外按选定后端检查本机运行环境。需要实测命名空间和挂载权限时，运行上面的 `visual_simulation.sitl.versions` 诊断。例中的输出目录须为新目录。

```bash
p=.venv/bin/python
plan=visual_simulation/experiments/preview-matrix.yaml
"$p" -m visual_simulation batch "$plan" --preflight
env -u DISPLAY -u WAYLAND_DISPLAY "$p" -m visual_simulation batch "$plan" --output visual_simulation/local/my-batch
```

计划顶层的 `jobs` 指定同时运行的实例上限，默认 1。命令行 `--jobs N` 覆盖计划，续跑时可单独调低并发数。Qt 后台实验按同一计划执行。先用 `--preflight` 看各例有效装配、保留范围、每块盘的新增容量和并发写入量。正常启动和续跑也会在创建新记录前执行[同盘容量检查](storage.md)。并发任务共享预留，检查失败时先核对已结束的记录。预检不获取控制锁。

本机 EGL 开发回归可把下面的计划放在 `visual_simulation/local/pairs.yaml`，再执行 `.venv/bin/python -m visual_simulation batch visual_simulation/local/pairs.yaml --output visual_simulation/local/pairs-01`。默认 `checkpoints`，各路实际曝光、解码、视觉和录像不变。视觉研究选 `events`。正式验收、专项压力测试和数据集制作显式设 `rig_retention: full`，使用 `--jobs 1`。

```yaml
jobs: 2
defaults:
  mode: sitl
  scene: ../layouts/pair-closed.json
  camera: refresh
  experiment: inspection04
  backend: egl
  seed: 42
  check: {terminal: "08", fused: 2, landed: true, photos: 4, media_drops: 0, downcam_drops: 0}
cases:
  - {name: pair-a}
  - {name: pair-b}
```

每个闭环拥有独立 PID、网络、IPC、挂载命名空间、共享内存、配置、状态与输出目录。各自的回环地址、端口和 ROS 域 231 可以相同。可在 `manifest.json` 检查 `preflight.namespaces`、`batch_jobs` 和会话号。并发上限不等于实测重叠数。批次内闭环共享一把宿主控制锁，ground_station 手动或别的自动控制端不能加入。样例无需获取此锁。首次中断停止派发，等待在途实例收尾，二次中断可能丢失记录。汇总始终按计划顺序写入，尝试目录单独保留。

`defaults` 提供运行参数和验收判据的默认值，`cases` 中每例有唯一名称。同名字段整体覆盖，单例指定 `check` 时须写全该例判据。`replace` 整体替换场景指定层。可选 `matrix` 将每例与所列轴做笛卡尔积。支持 `scene`、`camera`、`seed`、`strategy`、`fault`、`correction`、`generator`、`tracker`、`backend`、`camera_rig`、`sensors` 和 `rig_retention`。相对配置路径以计划文件为基准。镜头选择与机型绑定，不跨机复用外参。

在 `defaults` 或单例里，用 `overrides.camera_rig` 和 `overrides.sensors` 指定装配和启用的镜头。直接写在该层会触发预检错误。批量比较用 `matrix.camera_rig` 和 `matrix.sensors`。

留存策略优先采用 `matrix`，其次是单例、`defaults`、实验预设。`overrides.rig_retention` 与同层直接写 `rig_retention` 等效，两处指定不同值时预检报错。

- `batch.json` 按例保留期望、终态、证据、缺项和实际目录 `record`。`results.csv` 方便筛选，`summary.json` 分开统计完成、符合预期的失败、未达要求和证据不全。只有 `completed` 计入完成数。`expect: failed` 必须提供非空的 `reason`，建议同时用 `check` 核对保护动作，例如 `landed: true`、`fused: 0`。原因可为可接受原因列表，不能用进程报错代替保护。退出码 0 表示全部符合预期，1 表示未满足，130 表示中断。
- 中断后原命令加 `--resume`，指定相同 `--output`。目录锁阻止并发写入。核对原计划、解析后的场景与镜头、实验配置、资产摘要以及已通过记录的状态、指标和留存原片。精简档另核对下视时间线与录像曝光摘要。媒体批次额外复算文件摘要及解码 PTS。旧版未存摘要的原片只检查文件及计数。失败或中断的目录原样保留，新尝试使用 `.attempt-2` 等后缀。输入文件、代码或原生构建变化后应使用新目录，计划核对不覆盖外部引用文件的全部变化。
- 单例保存 `manifest.json`、有效场景/镜头/算法/实验 YAML、`timeline.jsonl`、选定范围内的原片、服务日志、飞行票据、BIN 和 `metrics.json`。自动实验有 `reproduce` 命令。ground_station 的交互节奏需人工复现，`executions`、`task_results` 和时间线记录多次执行。查看 `timing.clock`，新数据用单调时钟，旧数据仅能按接收 Unix 时间估算。读回命令如下。

```bash
r="$d/paired/round-two"
.venv/bin/python -m visual_simulation export --record "$r" --output "$d/export"
.venv/bin/python -m visual_simulation compare "$d/paired"/round-{one,two} --output "$d/compare"
.venv/bin/python -m visual_simulation workbench --record "$r"
```

导出含误差曲线、逐点真值误差、轨迹、事件、可用的同步表及媒体索引。机体终点保持段见 `final_holds`，落地另看 `ground_position_m` 和 `landed`。旧数据缺少 `on_ground` 时值为空，不能当作已确认落地。离线详细回放见[工作台](workbench/README.md)。

## 用 ground_station 手动飞行

在[原窗口启动隔离仿真](station.md#在原窗口启动)可选离线手动或[上位机巡检](station.md#原窗口上位机巡检)。下列步骤适用于独立科研子窗。

1. 运行 `.venv/bin/python -m visual_simulation station --scene fuyang`。也可在未连接、无任务且关闭自动实机连接的 ground_station 右击「初始化仿真」或顶栏，选「综合仿真 · ground_station 手动闭环」。将停止当前上位机模块。退出仿真后原界面恢复，需手动重连。直接入口不启动外部通讯。支持 refresh 下视、直线、巡线与自动寻码。可另启动原生规划会话做遇障悬停与自主避障。组合限制和锁定规则见 [ground_station 手动策略](station.md)。
2. 自检完成后静置待命。场景有两排货架、三个物理码、独立的 `configured_tags` 和十个目标。可编辑、排序和导入[显式巡检 CSV](scenes/fuyang.csv)。五列手工 CSV 保持普通航点。本机富阳航线只作布局参考，未用现场标记表声明真值。ground_station 自动预览不拍摄、不寻码、不开校准任务。
3. 「仿真选项」可为当前航线指定六列 `tag_pose.csv`，表头 `tag_id,x,y,z,yaw_deg,size_m`。手动指定优先于航线附表。修改航点撤销该绑定。发送时按本次所需 ID、服务实例、窗口版本保存到本轮目录并读回。没有表时用仿真缓存。移动场景实物码不会同步改独立表。
4. 选择生成器和跟踪器，手动起飞，获得悬停和控制权后发点。前三点为 FIRST 0、NEXT 2、NEXT 4。末点保持，手动降落，等待停桨与接地。可在同一会话再飞。主动停止或关闭保存记录。重启建立新物理世界。科研子窗不执行上位机媒体业务，自动巡检成品走后台专用计划。
5. 「打开工作台」重开只读观察窗，`--no-watch` 可只开 ground_station。`.venv/bin/python -m visual_simulation watch <会话目录>` 可重新附着。真值点默认关闭。工作台冻结、切换窗口和回放均不发送飞行命令。会话结束后从「回放本轮」查看本轮实际保留的相机帧、航线版本与事件。

## 模块边界

- [会话](session.py)只向本轮继承的 UNIX 顺序包套接字发送带会话号及递增序号的固定命令。[隔离端](sitl/station_link.py)用现有地面控制器。工作台只读原子快照，按会话和递增修订号取完整草稿。ground_station 消失时停止续租，不接替操作。实验入口与人工入口互斥。
- [启动检查](sitl/isolation.py)限制 PID、IPC、网络、挂载和发现域。只有回环、231、LOCALHOST。核实本轮 5760/5762 双向地址与进程、GPS 关闭、外部定位源和推力，飞前核对服务、原点与窗口。[机载参数回读](sitl/mission.py)要求 `simulation_calibration` 在定时校准时为 `true`，视觉校准或关闭校准时为 `false`。后台自动巡检在隔离区内只连本轮回环对端。原窗口上位机巡检的外部连接留在宿主，隔离进程不接收现场地址或凭据。
- [Odin 发布](sitl/odometry.py)使用隔离区内的独立 ROS 进程。继承的本地顺序包套接字只传源时间戳、测量位姿、速度与角速度。按源戳确认发布调用返回后才计入记录，回执不能证明订阅端已收到。报告分别统计排队、ROS 调用和交付间隔。
- [扰动](disturbances.py)的 `disturbances` 每项用 `at_s`（FDM 秒）、`waypoint`（从 1 开始）或 `event`（记录器首次发出的阶段名）触发一次。填写正数 `duration_s` 和 `action`，选择 `odin_freeze`、`odin_outage`、`camera_stop`、`hide_tags`。冻结保持读数、更新时间戳，中断不送包。ground_station 人工扰动持续 2 秒，取 `manual_injection.replay` 加入下次计划。原有 `odin` 漂移/跳变、`video` 丢帧/时钟/延迟、`shove` 侧向动力学受力仍单独生效。仅在仿真中使用。
- 原生避障先准备[外部 CPU 规划器](../src/avoidance_bridge/README.md)，设 `AVOIDANCE_WORKSPACE` 或使用同级 `dyn_small_obs_avoidance-ros2`。运行 `VISUAL_SIM_AVOIDANCE=1 bash visual_simulation/build_sitl.sh`，再跑避障计划。未构建时显式失败。`native_planner: true` 仅支持关闭校准的 `avoid` 和 `hover_on_obstacle`。普通 CHECK_LINE 演示与原生规划分开。
- [扫描](scanner.py)用真值及外参求射线首交，再按估计位置注册。真值不直接送入规划器。规划中心净空按各次下发时的活动几何及最多 20 ms 间距采样，单独报告。实际按相邻真值样本间机身和四个旋翼球心的弦段扫掠，负值为穿入。动态盒体用 `active_s` 半开区间。碰撞只记账，未模拟接触后的物理响应。
