# 双厂桌面路线的实显复验

在 HZ 登录桌面运行已解包的 Win64 版。按 [PresentMon 与 WDDM 采集说明](gpu.md)记录游戏进程和主交换链，启用 `-ExploreTiming -ExploreViewTrace`。每个进程独占一个新目录。首遍与热跑在同一进程内依次进行，留存预热和尾部。录制、抓帧和离屏计时单独运行。

## 菜单与实时预览

在富阳 04 号机的标准跟飞命令上加 `-BenchMenus -BenchFrom=52.25 -BenchDuration=1 -Bench4K -SiteMaximum -BenchVigor=1`，限帧测试以外保持不限帧。该模式在启动首页停留，进入固定姿态，依次打开暂停、设置和确认页，连续调暗、恢复灯光、旋转模型，再关闭菜单。结果写入 `menu.csv`。不与航线计时、脉冲或录像混用。

- 常规硬件光追和附加 `-FarmFastRT` 的高帧率光追分别测试。原版对照加 `-BenchMenu30 -BenchMenuLive -BenchMenuColdModel`，去掉第一项可单测限帧，继续去掉第二项可单测静态背景。三个选项都去掉时，已进场的飞机预览还会复用同一数据目录的机体材质。
- 实显沿用 `-Window -Measure`。按各阶段 QPC 范围统计主交换链，另跑离屏 `-FarmTiming`，按 `FarmOrdinal` 对齐 GPU 时间。稳定帧率统计跳过每页前 0.65 秒。切页响应单看首个动作到下一条记录中的 `previous_paint_qpc`，表示 Slate 生成绘制元素的完成时间，不含屏幕显示延迟。
- 离屏单独加 `-BenchMenuShots` 拍摄各页，机型固定角度供比对。计时轮持续旋转。用 `world`、`level`、`azimuth`、`limit` 核对实时画面、调光和恢复。普通菜单以 90 FPS 为上限，退出后恢复场景帧率设置。

## 识别回放边界和机体运动

每遍的 `run` 固定为 64 秒。富阳自由路线在第二次换廊途中到时，镜头还差约 21° 对正。首遍结束后，程序在终点保持 16 帧排空计时队列，回到起点预热 48 帧，再按相同轨迹热跑。记录这次切换时请区分 `drain`、`warmup` 和 `run`，保留完整日志及遍内所有长帧。桌面单独测量才能判断实显。

需要复查连续转向时，另用 `run.ps1` 的离屏出图流程，指定独立的 `-Runs`、`-Name` 和已打包的 `-Game`。附加选项为 `-Explore -ExploreDefaults -Airframe=04 -Site=fuyang -FarmRaster -noraytracing -FarmBenchmark=free -BenchFrom=61 -BenchDuration=6 -BenchCaptureFPS=60`。仅自由路线离屏出图可延至第 68 秒，计时上限仍为 64 秒。

横移复查改用 `-FarmBenchmark=follow -BenchFrom=28 -BenchDuration=5 -BenchCaptureFPS=120`。在 `benchmark.csv` 中，`frame`、`source_s`、`body_*_cm`、`plant_s`、`rpm1`、`phase1` 均对应已到期的完整状态。`shown_*_cm` 由实际放置的机身组件反算，`body_fraction` 表示显示位置在相邻两条记录间的时间比例。对齐画面使用 `route_s`，不可将同一源索引重复出现直接算作重复显示。

离屏运行 `-Explore -ExploreDefaults -ExploreCheck -SiteCheck -Airframe=04 -Site=fuyang -FarmRaster -noraytracing -LightingJourney -RetryRendererCheck` 时使用全新的 `-UserDir`。原检查恢复第 23 帧。另起一个进程并加 `-ExploreRealtime -ReplayMotionCheck`，在富阳 08 横移途中验证半帧恢复、暂停、装配往返、恢复播放和切回逐帧。两次都应产生 `explore-check.txt` 并写入 `passed`。

## 整理记录

在仓库根目录用项目 Python 执行。下例分析一组，目录名以实际采集批次为准。可以一次传入多组。按实际采集顺序给出路径，硬件光追、实时光栅、实时光栅、硬件光追各一次。完整 1080p 矩阵需要两厂、默认和全开两档灯光、自由和跟飞两条路线，共 32 个进程。重复测试用新目录，保留原始记录。

R89 起，`default` 为 60 路补光 100%、5 路顶灯 40%，`full` 仍为 65 路全开。旧版巡检档的亮度范围为 41%～79%，不要与新默认档混合评分。

```powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$root = 'F:\UE\Benchmarks\Task10\Desktop'
$runs = @("$root\fy-free-a1", "$root\fy-free-b1", "$root\fy-free-b2", "$root\fy-free-a2")
$out = Join-Path $root ('results-' + (Get-Date -Format 'yyyyMMdd-HHmmssfff'))
& $py -B -m visual_simulation.ue.raster_metrics @runs --output $out
& $py -B -m pytest -q -p no:cacheprovider tests/visual_simulation/test_ue_raster_metrics.py
```

每个目录需提供 `gpu.json` 中的 PID、会话与 QPC 频率，`present.csv` 使用 `--v1_metrics --qpc_time`。保留 `present-error.log` 并检查 ETW 错误。前台状态用 `process-events.csv` 中的 `game_foreground` 等事件核对。运行信息、画质读数和视口尺寸分别从 `benchmark.csv`、`explore-events.csv`、`explore-cvars.csv`、`explore-views.csv` 读取。`gpu.csv` 提供可选的 WDDM 采样。原始文件只读，结果目录必须不存在。

把已核验的桌面刷新率、驱动插帧状态和限帧状态分别写入 `context.json` 的 `refresh_hz`、`driver_frame_generation` 和 `driver_limit`。刷新率用数值，开关用 `off`、`on` 或 `unknown`。同批条件完全一致时也可用 `--refresh-hz`、`--driver-frame-generation`、`--driver-limit` 补充。`global_frame_generation` 和 `global_driver_limit` 单列全局观测值，不能凭此断定应用覆盖设置。显卡支持某功能、菜单显示关闭或显示数接近提交数，均不足以证明驱动插帧状态。

旧版只有 `drive-events.csv` 时，按 `walk_begin` 和 `walk_end` 复算。传入单个进程目录及 `--qpc FIRST LAST` 可诊断任意区间。两种方式都只供定位问题。

## 读取结果

- `segments.csv` 每段一行，保留主链提交和实显帧数、速率、中位间隔、P95、P99、最大间隔、超过 16.67 ms 的占比和平均间隔距预算的差值。正差表示超时。内部尺寸取自不透明绘制后的实际视口。`same_source_pairs` 和 `moving_camera_on_same_source` 分别统计复用上个源状态以及其中相机仍在移动的相邻画面对数。
- `windows.csv` 从路线起点每 0.1 秒开一个完整的 1 秒窗口。按 `[t, t + 1)` 统计已确认、显示时刻唯一的更新数，保留空窗。连续 20 个采样点低于 55 即判为持续掉速。
- `stalls.csv` 逐项列出超过 33.33 ms 的实显间隔、两端显示 QPC、后一次更新的提交 QPC 和提交前最近的轨迹点。游戏线程、渲染线程和显示有队列延迟，`pose_age_ms` 只表示与打点的时间差。相同场地、记录、光照、路线、模式、画质及分辨率下，不同遍次同一动作相距不超过 0.25 秒的长帧按疑似重复卡顿处理，保守判为未通过并保留定位信息。应重跑该段核查原因。无长帧时省略此文件。
- `profile-timeline.csv` 仅在开发版另跑 `-FarmTiming` 且有 `passes.csv` 时生成。按 `FarmOrdinal = ordinal + 1` 将线程、等待、GPU 分项和绘制统计与路线关联。避免把重用的源帧号当作渲染步。未匹配的行不补零。用 `profile_frames` 与 `frames` 核对覆盖率。GPU 工作可以重叠，分项不可相加。只有离屏轨迹和分项时也能分析，保留实显未验证。
- `summary.json` 保留完整设置、统计覆盖率、显存、分段和分组结果。`issues` 列出条件缺失和不匹配，`failures` 保留实测越线项。`timing_thresholds_met` 仅表示可计算的帧时间指标是否满足数值线。验收还要看 `status` 和证据。汇总按冷热分别比较两次测量的均值与极差。

`lifecycle` 记录本段前最近一次加载及本进程的退出、释放耗时。冷热两段共享同一加载过程，做进场统计时只计一次。`control_ready` 表示程序可交互，`warmup_end` 表示预热完成，画面是否稳定要另看原速片段。`release` 以 WDDM 进程计数器消失的采样时刻为准。

光栅正式轮次须显式以 `-noraytracing` 启动。检查轨迹的 `rhi_rt` 与 `explore-cvars.csv` 的 `rt_active`，二者均读取实际启用状态。后者的 `rhi_rt`、`rhi_inline`、`rhi_shaders` 记录能力。跨文件合并时应保留来源。

按 `stage=run` 首尾 QPC 选取目标 PID 在此区间内提交最多的交换链。用 `QPCTime + round(msUntilDisplayed × qpc_hz / 1000)` 恢复显示时刻，只取 `Dropped=0` 且延迟为正的确认帧。区间内提交的最后一帧可能在区间后显示。去重并按显示时间排序，用 `(N − 1) × qpc_hz / (末次显示 QPC − 首次显示 QPC)` 计算实显速率。丢弃、未确认和显示时刻重复分别列数。

完整路线为 64 秒。每个光栅热跑都须实显至少 60 FPS，无持续掉速，提交 P95 不超过 16.67 ms、P99 不超过 20 ms。两次光栅首遍和两次热跑均须无重复卡顿、无单次超过 50 ms 的实显间隔。每组单独判定，八组全部达标才报告 `native_1080p=pass`。硬件光追性能、机载灯压力轮次 `spot=1`、限帧和超分另列。设置不符、证据不全或显示受限时保留 `unverified`。质量、无 DXR、动态功能和科研隔离还需各自的验证证据。
