# 双厂全场巡检与 04 三相机

本页用于本机软件仿真。首次运行先按[隔离闭环说明](README.md#本机隔离闭环)准备模拟栈、EGL、植株求解器和[媒体依赖](inspection_media/README.md)。后台实验只使用本机专用网络、IPC 和进程命名空间。无需连接飞机、部署服务或更改生产参数。仿真记录不能证明实机安全。

查看[平台整合复测](platform-results.md)与[原双厂对照](multihall-results.md)，可比较原十点、双廊、完整五廊和自定义三廊的覆盖、校准、交付时序、告警及未测范围。

## 选图和冻结任务

[富阳](layouts/fuyang.json)每廊 15 跨共 30 米，[建德 04](layouts/jiande-04.json)每廊 20 跨共 40 米。两厂各五廊、两侧、六层。架长和廊数取自需求估计，净宽、层距和建筑边界沿用模型或由布局推导，均未现场量测。两端联络道和起降区不计入架长。建德第 2 版西行时机头仍朝东，左右云台按实际姿态匹配架面。[第 1 版](layouts/jiande.json)保留原转向作对照。旧 `strawberry_fuyang`、`strawberry_jiande` 继续使用原单廊。

在仓库根目录执行。只需指定 L1 文件与后端，标准巡检按同一预设解析装配。建德 04 将 `src` 改成 `"$v/layouts/jiande-04.json"`。自定义场景直接使用 UE 或 Qt 导出的 L1 JSON。编辑流程见[工作台](workbench/README.md#多廊巡检布局)，未通过检查的草稿不能派发。

```bash
p=.venv/bin/python
v=visual_simulation
src="$v/layouts/fuyang.json"
backend=egl   # 本机 Linux Vulkan 改成 ue
farm=$("$p" -c 'import sys; from visual_simulation.layout import load_layout; print(load_layout(sys.argv[1])["farm"])' "$src")
mkdir -p "$v/local"
work=$(mktemp -d "$PWD/$v/local/${farm}-XXXXXXXX")
"$p" -m visual_simulation.layout "$src" --output "$work/layout.json" --anchors "$work/anchors.json"
```

两厂默认各有 60 个架面层位单元。每层首尾各一个双侧拍摄点，默认也是 60 个事件，两个数字分别来自架面和拍摄计划。一次事件由左右各一张业务原片与同刻下视索引组成。单跨布局、部分启用层位和非默认视野要按实际生成结果核账。

## 选择成像后端

EGL 使用 [inspection04](experiments/inspection04.yaml)，可直接跳到下一节。旧十点和三路巡检使用不同装配与任务，比较时保持同一场地、计划、控制构建和种子。

Linux Vulkan 使用匹配的协议 2 可执行文件和原生数据。先把 `VISUAL_SIM_UE` 设为本机打包后的可执行文件绝对路径。按下列命令从同一布局生成并核验数据。烘焙依赖见[烘焙说明](ue/bake.md)。已有匹配版本时可直接指定数据根目录并用最后一条核验命令。

```bash
test -x "$VISUAL_SIM_UE"
export VISUAL_SIM_UE
export VISUAL_SIM_UE_DATA="$work/native"
dir="$VISUAL_SIM_UE_DATA/$farm"
"$p" -m visual_simulation.ue.export --layout "$work/layout.json" --output "$VISUAL_SIM_UE_DATA"
"$p" -m visual_simulation.ue.bake --folder "$dir" --output "$dir/static.bin" > "$dir/bake.json"
"$p" -m visual_simulation.ue.export --verify --layout "$work/layout.json" --output "$VISUAL_SIM_UE_DATA"
```

[inspection04-ue](experiments/inspection04-ue.yaml) 用 `video.ue_mega` 指定科研相机的 MegaLights 光照网格。0 为全网格，1 横向二分，2 横纵各二分。离线采集的 `--mega` 接受相同编号。各档下视仍为 1920×1200，左右仍各 1920×1080，各 30 Hz。光照档改变后应复核低照、遮挡及角点误差。[04-ue](cameras/04-ue/camera_rig.json) 只调整下视曝光到 2564.884 µs，避免灯下深色胶带过亮。省略 `ue_mega` 或离线采集不传 `--mega` 时，MegaLights 关闭。`--experiment inspection04 --backend ue --camera-rig 04` 可复跑该条件与原曝光。要用原曝光与 MegaLights 全网格，在 `inspection04-ue.yaml` 的副本中将 `video.ue_mega` 改成 0 并指定 `--camera-rig 04`。显式对照保留操作者的装配，预检会显示差异。UE 启动失败或资产不匹配时保留错误并排查，不能把另一次 EGL 的结果记到 UE 名下。

## 完成一次连续任务

三路异频压测见 [Linux UE 复跑与实测](ue/throughput.md)。先在同一装配上核对[持续写入量和队列](ue/throughput.md#需要多快的存储)。后处理和其他高负载验证与正式航次错开。

```bash
run="$work/$backend"
args=(run --mode sitl --scene "$work/layout.json" --camera refresh --experiment inspection04
      --sensors all --backend "$backend" --rig-retention full --seed 42 --output "$run")
"$p" -m visual_simulation "${args[@]}" --preflight
"$p" -m visual_simulation.profile_run "$run-profile.jsonl" "${args[@]}"
```

正式验收独占主机，显式选择 `full`。`9cb9b94` 的 04 预设已是全量，复现该提交时删去 `--rig-retention full`。日常开发使用当前 04 预设的 `checkpoints`，视觉研究或定位复现可选 `events`。先读预检摘要。核对修订、计划、标定、容量和缺项后再执行最后一行。运行目录中的 `camera_rig.json`、`inspection_plan.json` 分别保存生效装配和任务，后者含 `aisles`、`legs`、`checkpoints`、`calibrations` 和 `transitions`。

程序先冻结实验、标定、原生资产和业务航线，再启动独立的 ArduCopter SITL、MAVROS、模拟 Odin、项目控制器、巡线和真实校准服务。检查 `manifest.json` 中 `preflight.devices` 只有 `lo`，ROS 域 231，初始修正版本及滑窗为零，飞控与媒体均使用隔离端点。自检的 `valid` 指已有定位修正是否有效，空初始条件应为假。禁止直接进入隔离工作进程。

后台通过 02/03 发起同一个任务。机体在架端外换层，在允许的联络道横移，沿规划段使用原控制参考。观察端不能发控制指令。结束时核对返程、停桨、每次 09、录像收尾和最终 08。按一次 Ctrl+C 会请求安全收尾，等待仿真落地和日志回拷。新一轮使用新目录。长任务需要为三路原片、录像、时间线和回放预留足够空间，先用[封闭东端](layouts/pair-closed.json)短程量测实际写入量。

## 逐项核账

```bash
"$p" -m visual_simulation.coverage --record "$run" --output "$run/coverage.json"
"$p" -m visual_simulation.flight_audit "$run" --output "$run/flight-audit.json"
"$p" -m visual_simulation.inspection_review "$run" --verify-images --verify-media 08 --with-replay --output "$work/review"
```

覆盖评分和控制审计各做一次，已有匹配结果可沿用。最后一条命令在新目录中联合导出验收页、`inspection_media.json` 和 `replay/`，共用逐帧核对和录像解码证据。完整原片留在本机时直接运行。已分卷时按[接收端核验](inspection_media/README.md#在存放原卷的主机核验)为最后一条命令追加 `--original-report 报告文件 独立确认的摘要`，或指定 `--original-volumes 本机整套分卷目录`。诊断已知中止轮时将 `08` 改成 `0D`，仍保留失败判定。

- [装配与时序](sitl/rig-feed.md)在 `exposures.jsonl` 按会话、相机和序号记录。业务区间按 `media/summary.json` 的分路期望数、接收数、解码数和媒体索引核算。下视在导航准备和收尾阶段也可能有额外曝光。不能简单要求全记录三路总数相同。
- [覆盖核验](coverage.py)使用连续真值、实际采用的线、入口校准、原片、相机视锥和场景盒体遮挡。架面区间沿标牌高度评价。该指标没有逐像素重建所有动叶造成的细小遮挡。有效换廊需要前廊出界、实际连接轨迹、下一廊入界、校准、恢复巡线和后续有效抓拍。
- [逐段巡线](line/sections.py)结果在 `coverage.json` 的 `line_audit` 中。每次过廊按航段分别列输入、有效观测、控制机会和实际采用。若同层首末检查点间的连续区间有机会但全程零采用，会单独标出。单个检查点不形成区间，证据不足时保留未知。几何覆盖与业务终态都不能证明持续巡线。
- 五球与扩展包络告警均保留。必要时用[完整机架和动态植株复核](factory/physics.md#多廊-04-轨迹复核)检查几何分离，不能用复核值改写原判。异常航次可用 `inspection_media --expected 0D` 查看拒收证据，`coverage` 会保留未完成区间并返回失败。
- [控制审计](flight_audit.py)分开核查控制周期、定位链、VISP、照片时刻和校准交接。配对比较用 `--baseline` 和 `--candidate` 分列相同输入的多次记录。进程组 RSS 含共享页，GPU 使用率和显存为整卡读数。
- 用浏览器打开 `$work/review/index.html`。可向[离线页命令](inspection_review/README.md)同时传多厂或多轮目录。移动页面时保留它与记录的相对路径。录制时已存盘的检查点、逐帧曝光和媒体摘要分别核验。
- 用 `"$p" -m visual_simulation workbench --record "$run"` 查看同源时间线。交给独立 UE 观察器的内容为同版布局、装配、原生数据和 `$work/review/replay`，见[状态桥与断开恢复](ue/bridge.md)。原始记录目录含本机路径与诊断，不能当作交接包整体外发。

### 从交换区复核已交接的回放

任务 9 双厂回放可从 HZ 的 `Task9/from-ubuntu` 目录按具名收据取回。任务 10 同类具名包在以下命令中加 `--task 10`，本地目录相应为 `visual_simulation/local/ue-exchange/Task10/from-ubuntu`。用交接时保存的完整 SHA-256 赋给 `sha`，将收据中的文件名赋给 `name`。只接受 `b-<fuyang 或 jiande>-<complete 或 record>-<七位提交号>.tar`。常规 `pull` 仍读取 `from-hz`。合成 JPEG 分卷另用[原片取回](inspection_media/README.md)流程。

```bash
"$p" -m visual_simulation.ue.exchange pull --own-replay "$sha" "$name"
```

工具检查网线、主机、远端摘要与临时文件，保留本机同名异内容的文件。下载到 `visual_simulation/local/ue-exchange/from-ubuntu` 后不会自动解包。先核对 `handoff.json` 中的会话、场地、标定和逐件摘要，再放入新目录复播。回放包可能包含失败记录，取回校验只证明内容一致。

## 对照和故障复测

将 `src` 改为 [two.json](layouts/two.json)、[反向生菜](layouts/pair-reverse-lettuce.json)或[单端联通](layouts/pair-closed.json)分别验证转廊。不同布局需重新生成和核验原生层。非草莓材质和作物动力学没有现场标定。以下变体均在实验副本上设置，验收与默认全程分开统计。

| 变体 | 设置或复核位置 |
| --- | --- |
| 下视 60 Hz，左右各 30 Hz | 为 `args` 加上 `--camera-rig 文件路径` 指定[异频装配](cameras/README.md#异频对照)。EGL 选 `inspection04` 和 `04-mixed/camera_rig.json`，UE 选 `inspection04-ue` 和 `04-ue-mixed.json` 以保留光照网格 2。预检和启动使用同一文件 |
| 常驻和媒体恢复 | 在实验 YAML 顶层加 `inspection_rounds: [normal, normal]`，或 `[failed_video, normal]`。按 `media/round-NN` 和各轮票据检查 [重启边界](inspection_media/README.md#常驻故障与独立成像验收) |
| 视觉研究 | `rig_retention: events` 保留下视全部原片、双侧事件原片和全部录像。全量原片验收显式用 `full` |
| 功能回归 | `rig_retention: checkpoints` 录制全部曝光并保存每个检查点三路原片。录像中普通帧只留索引、摘要、字节数及录像。见[原片保留范围](inspection_media/README.md)，不计入全量原片验收 |
| 退化与恢复 | 按[退化实验](defects.md)运行相同源姿态和相同闭环路线，分别统计干净、轻度、重度及恢复结果 |
| 观察窗和手动策略 | [工作台](workbench/README.md)和 [ground_station](station.md) 分别核验观察与手动派发。ground_station 手动巡检不提供完整后台业务证据 |
