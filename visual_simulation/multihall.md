# 双厂全场巡检与 04 三相机

本页用于本机软件仿真。首次运行先按[隔离闭环说明](README.md#本机隔离闭环)准备模拟栈、EGL、植株求解器和[媒体依赖](inspection_media/README.md)。后台实验只使用本机专用网络、IPC 和进程命名空间。无需连接飞机、部署服务或更改生产参数。仿真记录不能证明实机安全。

## 选图和冻结任务

[富阳](layouts/fuyang.json)每廊 15 跨共 30 米，[建德](layouts/jiande.json)每廊 20 跨共 40 米。两厂各五廊、两侧、六层。架长和廊数取自需求估计，净宽、层距和建筑边界沿用模型或由布局推导，均未现场量测。两端联络道和起降区不计入架长。旧 `strawberry_fuyang`、`strawberry_jiande` 继续使用原单廊。

每次选一套场地和后端，在仓库根目录执行。下例创建独立工作目录，建德改为 `farm=jiande`。自定义场景把 `src` 换成 HZ 或 Qt 导出的 L1 JSON，`farm` 跟随文件的同名字段。只编辑时可用[工作台](workbench/README.md#多廊巡检布局)，未通过检查的草稿不能派发。

```bash
p=.venv/bin/python
v=visual_simulation
farm=fuyang
src="$v/layouts/$farm.json"
mkdir -p "$v/local"
work=$(mktemp -d "$PWD/$v/local/${farm}-XXXXXXXX")
"$p" -m visual_simulation.layout "$src" --output "$work/layout.json" --anchors "$work/anchors.json"
"$p" -m visual_simulation.inspection_plan "$work/layout.json" --camera-rig 04 --output "$work/plan.json"
"$p" -m visual_simulation.camera_rig 04 --save "$work/camera_rig.json"
```

检查 `plan.json` 中的 `aisles`、`legs`、`checkpoints`、`calibrations` 和 `transitions`。两厂默认各有 60 个架面层位单元。每层首尾各一个双侧拍摄点，默认也是 60 个事件，两个数字分别来自架面和拍摄计划。一次事件由左右各一张业务原片与同刻下视索引组成。单跨布局、部分启用层位和非默认视野要按实际生成结果核账。

## 选择成像后端

EGL 使用 [inspection04](experiments/inspection04.yaml)。旧十点和三路巡检使用不同装配与任务，比较时保持同一场地、计划、控制构建和种子。

```bash
experiment=inspection04
backend=egl
```

Linux Vulkan 使用匹配的协议 2 可执行文件和原生数据。先把 `VISUAL_SIM_UE` 设为本机打包后的可执行文件绝对路径。按下列命令从同一布局生成并核验数据。烘焙依赖见[烘焙说明](ue/bake.md)。已有匹配版本时可直接指定数据根目录并用最后一条核验命令。

```bash
experiment=inspection04-ue
backend=ue
test -x "$VISUAL_SIM_UE"
export VISUAL_SIM_UE
export VISUAL_SIM_UE_DATA="$work/native"
dir="$VISUAL_SIM_UE_DATA/$farm"
"$p" -m visual_simulation.ue.export --layout "$work/layout.json" --output "$VISUAL_SIM_UE_DATA"
"$p" -m visual_simulation.ue.bake --folder "$dir" --output "$dir/static.bin" > "$dir/bake.json"
"$p" -m visual_simulation.ue.export --verify --layout "$work/layout.json" --output "$VISUAL_SIM_UE_DATA"
```

[inspection04-ue](experiments/inspection04-ue.yaml) 用 `video.ue_mega` 指定科研相机的 MegaLights 光照网格。0 为全网格，1 横向二分，2 横纵各二分。离线采集的 `--mega` 接受相同编号。各档下视仍为 1920×1200，左右仍各 1920×1080，各 30 Hz。光照档改变后应复核低照、遮挡及角点误差。要跑常规 UE 渲染，使用 `experiment=inspection04` 并指定 `backend=ue`。UE 启动失败或资产不匹配时保留错误并排查，不能把另一次 EGL 的结果记到 UE 名下。

## 完成一次连续任务

```bash
run="$work/$backend"
"$p" -m visual_simulation.profile_run "$run-profile.jsonl" run --mode sitl \
  --scene "$work/layout.json" --camera refresh --camera-rig "$work/camera_rig.json" \
  --experiment "$experiment" --sensors all --backend "$backend" --seed 42 --output "$run"
```

程序先冻结实验、标定、原生资产和业务航线，再启动独立的 ArduCopter SITL、MAVROS、模拟 Odin、项目控制器、巡线和真实校准服务。检查 `manifest.json` 中 `preflight.devices` 只有 `lo`，ROS 域 231，初始修正版本及滑窗为零，飞控与媒体均使用隔离端点。自检的 `valid` 指已有定位修正是否有效，空初始条件应为假。禁止直接进入隔离工作进程。

后台通过 02/03 发起同一个任务。机体在架端外换层，在允许的联络道横移，沿规划段使用原控制参考。观察端不能发控制指令。结束时核对返程、停桨、每次 09、录像收尾和最终 08。按一次 Ctrl+C 会请求安全收尾，等待仿真落地和日志回拷。新一轮使用新目录。长任务需要为三路原片、录像、时间线和回放预留足够空间，先用[封闭东端](layouts/pair-closed.json)短程量测实际写入量。

## 逐项核账

```bash
"$p" -m visual_simulation.inspection_media "$run"
"$p" -m visual_simulation.coverage --record "$run" --output "$run/coverage.json"
"$p" -m visual_simulation.flight_audit "$run" --output "$run/flight-audit.json"
"$p" -m visual_simulation.ue.record "$run" --output "$work/record"
"$p" -m visual_simulation.inspection_review "$run" --verify-images --output "$work/review"
```

- [装配与时序](sitl/rig-feed.md)在 `exposures.jsonl` 按会话、相机和序号记录。业务区间按 `media/summary.json` 的分路期望数、接收数、解码数和媒体索引核算。下视在导航准备和收尾阶段也可能有额外曝光。不能简单要求全记录三路总数相同。
- [覆盖核验](coverage.py)使用连续真值、实际采用的线、入口校准、原片、相机视锥和场景盒体遮挡。架面区间沿标牌高度评价。该指标没有逐像素重建所有动叶造成的细小遮挡。有效换廊需要前廊出界、实际连接轨迹、下一廊入界、校准、恢复巡线和后续有效抓拍。
- 五球与扩展包络告警均保留。必要时用[完整机架和动态植株复核](factory/physics.md#多廊-04-轨迹复核)检查几何分离，不能用复核值改写原判。异常航次可用 `inspection_media --expected 0D` 查看拒收证据，`coverage` 会保留未完成区间并返回失败。
- [控制审计](flight_audit.py)分开核查控制周期、定位链、VISP、照片时刻和校准交接。配对比较用 `--baseline` 和 `--candidate` 分列相同输入的多次记录。进程组 RSS 含共享页，GPU 使用率和显存为整卡读数。
- 用浏览器打开 `$work/review/index.html`。可向[离线页命令](inspection_review/README.md)同时传多厂或多轮目录。移动页面时保留它与记录的相对路径。录制时已存盘的检查点、逐帧曝光和媒体摘要分别核验。
- 用 `"$p" -m visual_simulation workbench --record "$run"` 查看同源时间线。交给独立 UE 观察器的内容为同版布局、装配、原生数据和 `$work/record`，见[状态桥与断开恢复](ue/bridge.md)。原始记录目录含本机路径与诊断，不能当作交接包整体外发。

## 对照和故障复测

将 `src` 改为 [two.json](layouts/two.json)、[反向生菜](layouts/pair-reverse-lettuce.json)或[单端联通](layouts/pair-closed.json)分别验证转廊。不同布局需重新生成和核验原生层。非草莓材质和作物动力学没有现场标定。以下变体均在实验副本上设置，验收与默认全程分开统计。

| 变体 | 设置或复核位置 |
| --- | --- |
| 下视 60 Hz，左右各 30 Hz | 用 [camera_rig --examples](cameras/README.md) 的 `04-mixed/camera_rig.json` 替代装配，同时用于预检和启动 |
| 常驻和媒体恢复 | 在实验 YAML 顶层加 `inspection_rounds: [normal, normal]`，或 `[failed_video, normal]`。按 `media/round-NN` 和各轮票据检查 [重启边界](inspection_media/README.md#常驻故障与独立成像验收) |
| 重复负载 | `rig_retention: events` 保留下视全部原片、双侧事件原片和全部录像。全量原片验收用默认 `full` |
| 退化与恢复 | 按[退化实验](defects.md)运行相同源姿态和相同闭环路线，分别统计干净、轻度、重度及恢复结果 |
| 观察窗和手动策略 | [工作台](workbench/README.md)和 [V5](station.md) 分别核验观察与手动派发。V5 手动巡检不提供完整后台业务证据 |
