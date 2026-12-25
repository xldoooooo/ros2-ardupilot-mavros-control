# HZ 的 DX12 负载与窗口帧间隔

[双机入口](README.md)的 `--measure` 对本轮 UE 进程采集 WDDM 计数器。独立版用 `--game` 指定已打包轮次。记录交互窗口时再加 `--window`，在已登录的桌面运行同一二进制，并用驱动自带的 PresentMon 采集对应 PID。窗口测量需要可用的 ETW 权限。普通 SSH 会话 0 离屏回放只能验证渲染吞吐。

## 复跑

先按工程说明生成并同步资产。每轮给 `--run` 取新名字，用 `--measure` 加在 `--` 之前。最高画质测量关闭垂直同步、帧率上限、动态分辨率和回放限速，记录实际渲染比例、窗口尺寸及显卡。另开一轮测 1080p 展示窗口，核对实际屏幕刷新率、限帧和同步设置。窗口开关不负责切换登录会话。

以下命令用已同步的富阳样板段测 DX12 离屏负载。启用 `-Prime` 会先完整播放同一段运动，覆盖首次启桨和叶片形变涉及的管线状态。测量时不再预热或抓图。对照首次播放卡顿时另开一轮移除 `-Prime`。不要将这两轮的指标合并。

```bash
run_farm_hz --run "uncapped-$id" --capture --measure -- -Sample -FarmReplay=demo \
  -View=follow -Prime -Warmup=90 -Mega -Temporal -Bounce -FloorOcclusion -BedOcclusion \
  -Overlap -LumenReflections -HitLighting -FarmTiming \
  -ResX=3840 -ResY=2160 -ForceRes -Scale=100
```

回传后从仓库根目录运行下列命令，路径按实际轮次替换。

```bash
.venv/bin/python -m visual_simulation.ue.gpu "$out/uncapped-$id" "$out/window-$id"
```

每轮目录生成 `gpu-summary.json`，以及原始时间分辨率的 `gpu-timeline.csv`、`gpu.svg` 和按秒汇总的 `gpu-seconds.csv`、`gpu-seconds.svg`。绘图使用[仿真环境](../README.md)中可选的 Matplotlib。没有绘图库时仍可查看统计与时间序列。

## 如何看整秒曲线

从第一条实测源帧起每秒分一格。一个原始计数区间跨越整秒边界时，按 QPC 重叠时长分配权重，假定区间内部速率相同。两条曲线对比同一块物理卡上同一 3D 引擎的全进程占用与 UE 占用。最忙引擎计数另存于 CSV 和 JSON。灰底表示不足一秒的片段，空白表示缺少计数器数据。缺口两侧独立计算。

`one_second` 的分位数只统计完整一秒且连续覆盖的格子。首尾短段和缺口旁的片段在 `partial` 中单列，未覆盖时长分别记在 `uncovered_head_s`、`uncovered_inside_s` 和 `uncovered_tail_s`。检查整段负载时同时看原始时间加权均值和短段。短窗口计数增量有时会超过窗口长度，`over_100_samples` 记录次数。保留读数以便复查，不能把它解释成显卡实际超过满载。

## 核验原始记录

- [MeasureGpu.ps1](StrawberrySim/Source/MeasureGpu.ps1) 在调用进程内每轮等待 250 ms，实际采样间隔另含查询耗时。进程退出后一次写出 `gpu.csv` 和 `gpu.json`。核对后者的进程、会话、适配器 LUID 与 UE 渲染日志。LUID 随系统环境变化，每轮从 GPU 性能计数器实例和 DirectX 设备记录解析。
- [gpu.py](gpu.py) 以 Win64 QPC 对齐 `frames.csv` 首末帧。只统计完整落在预热后回放区间的采样。核对 `covered_s`、`span_s` 与覆盖率。时间序列中 `frame_first`、`frame_last` 是该区间提交的首末源帧号。卡顿期间可能没有提交，保留空帧号和实测负载。
- 选择目标进程累计 3D 执行时间最多的物理卡和引擎。利用率按 [Timer100Ns](https://learn.microsoft.com/en-us/windows/win32/wmisdk/timer-algorithm-counter-types) 的运行时间增量除以测量时长计算。`ue_3d_pct` 是 UE 在这个引擎上的占比，`adapter_3d_pct` 包含同引擎的其他进程。`adapter_busy_pct` 依照 [Windows 任务管理器](https://devblogs.microsoft.com/directx/gpus-in-the-task-manager/) 的方式逐区间选择全卡最忙引擎。各引擎可以并行，不能相加。只统计 UE 有记录的引擎，其他进程只有在区间两端都存在同名计数器时才计入。原值保留计数器抖动，均值按时间加权，分位数按采样区间统计。查看最低值、P05、均值与整段曲线，单独的峰值不能证明持续饱和。
- `ue_dedicated_mib` 和 `ue_local_mib` 取自进程计数器。`dedicated_mib` 和 `shared_mib` 取自适配器计数器。跨进程共享的分配可能计入多个进程，不能把进程显存简单相加。

## 如何读窗口帧率

[PresentMon](https://github.com/GameTechDev/PresentMon/blob/main/README-ConsoleApplication.md) 使用本轮唯一的 ETW 会话、`--v1_metrics` 与 `--qpc_time`，保留未显示的提交，关闭输入追踪。分析 `present.csv` 中目标 PID 在回放区间提交次数最多的交换链。`source` 统计源状态提交，`window.present` 统计 Present 调用，`window.display` 统计实际显示更新。三者分别列出有效帧率和间隔中位数、P95、P99、最大值。

按 Present 调用时刻选择样本。按 [v1 指标定义](https://github.com/GameTechDev/PresentMon/blob/v2.3.0/PresentMon/OutputThread.cpp#L236-L257)，将 `msUntilDisplayed` 还原成 QPC 刻度，加到 `QPCTime` 上。由此还原的显示时间可能略晚于最后一次源提交。丢弃、未确认、重复的显示时间单列为 `dropped`、`unconfirmed`、`duplicate_display_times`。仅确认且唯一的显示时刻计入显示帧率。用 `display_interval_error_ms` 核对复原间隔与 ETW 原列 `msBetweenDisplayChange` 的绝对偏差，跳过涉及窗口外前帧的首个间隔。检查会话、交换链数、显示模式、`warnings` 和 `present-error.log`。缺失显示证据时保留未验结论。
