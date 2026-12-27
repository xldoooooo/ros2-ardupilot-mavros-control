# 巡线对照实验

先看[分版本闭环结果](results.md)。[主对照](evidence/pairs.csv)覆盖 32 对，[复测](evidence/retest-pairs.csv)按 turns 和 g1 标出折返修正与视觉更新后的子集。后文给出复跑入口。

3.8 引入[共享下视与自动寻码](../search/README.md)。原记录按 `released` 核对相机独占交接。新记录按 `calibration_hold` 核对原入点，寻码期间可继续采用巡线修正。已有巡线读者在正式采样和融合时保持流，但控制器暂停采用。审计分别检查读者生命周期与正式作业至融合期间的控制日志。

## 比较前的约定

以平台已独立通过的三 Tag 往返、refresh 镜头、种子 42 为主场景。先运行原接口的 straight 和 multi 各三次，再在新接口复测两组。未看巡线结果前固定下列计算。只在同一路线、相同标定、扰动、相机参数、初始状态、种子及 Tag 策略下配对。配对还核对实际启动的程序摘要、飞控参数、控制配置、安装角、原点偏移和默认参数文件。每次从独立的空窗口、空修正和全新 SITL 开始。原始记录和失败试次均保留。

- 在实际飞向相邻两航点的时间内，以 FDM 世界坐标投影至原任务有向线段的法向。首点没有上一个航点，单独报告到点。每次 Tag 的独占校准阶段另分窗处理。终点误差取最后任务完成事件对应的真值水平距离。缺少必需的真值或校准证据时不能通过。
- 分列全航线、逐腿、有线、缺线和重获。可见性来自实验结束后的虚拟相机几何标注，首次看到胶带及缺线后重新入画分开计算。重获窗口为再次入画起 0.4 s 内的有线帧，约为前述短线有效视场。没有对应样本留空。用于控制的判断只来自图像、标定和按生产协议送达的运动状态。
- 实际速度为 FDM 水平速度。以源时钟相邻速度差分计算水平加速度，同时检查约 10 ms 的速度差、加速度差峰值和航点前后变化。无效间隔不插值。按应用前、应用至融合完成、恢复首秒分列物理保持、水平位移、航向与动态峰值。由[平台的同周期记录](../phases.py)取参考与控制位置之差，按真值与控制航向之差转入物理坐标，再加对应的真值位置。这样可以在 EKF 换基期间核对物理锚点。raw 线的重新表达另用实际生效变换验算。
- 位置判别界按平台约定取双方的水平分辨预算之和，再加两端基准重复全距。速度预算按峰值加速度乘时间分辨率并加 2 µm/s，加速度预算按峰值加加速度乘时间分辨率并计入源速度差分量化。10 ms 增量再计两端读数。变化落在分辨界内标为本实验等价，不能据此主张完全相同。任务未完成、误跟、过期采纳、旧修正叠加或任一主要指标变差超界时优先报告退化。无退化且至少一个主要指标改善超界才记改善。逐腿和区域异常单列调查。
- 标准路线 3.6 的六次先验记录水平分辨率约 5.0–5.5 mm。直线终点误差全距 0.49 mm，直线加 Tag 为 0.60 mm。原始约 400 Hz 真值与坐标一致性、重复波动和接入后的各项界限随结果表保留。

## 输入边界

主对照保留最初的原始镜头畸变。新版平台可以在单个实验的 `video` 显式选择 `rectify: true`。此时算法收到校正图像对应的标定，物理镜头与残余畸变只用于渲染和事后投影。旧版平台不识别这个选项，复跑 3.6 时使用变更前的同一清单。

在仓库根目录运行。需要[平台的 SITL 依赖](../README.md)和[现场纹理](../field/README.md)。实机部署不需要本目录。平台只在本机隔离的 ROS 231、独立回环和临时共享内存中运行。启动前检查飞控地址、外连、窗口、修正和模拟等待。保留每轮 `manifest.json` 中的预检快照。

- [场景清单](../experiments/line-pairs.yaml)的每行展开为两次独立任务。只改变航点策略及显式的视觉故障开关。使用平台的航点、渲染器、模拟 Odin、Tag 服务、桥接和飞控，不给巡线进程场景或真值。
- [相机适配](ros_input.py)接收压缩图像、时间戳、镜头配置及生产控制器的有界状态包，调用与机载相同的 [Vision](../../line_follow/worker.py)。`logs/line-input.jsonl` 记录处理顺序和消费端实际确认的历史。多镜头 SITL 停服后将内存盘原文无损归档为 `logs/line-input.jsonl.gz`，复放和审计自动识别这两种格式。离线复放从原 JPEG 和这些包重新计算，逐帧核对几何、原因、同步来源、ROI、质量、线段、短时跟踪置信度和是否依赖历史关联。计时值不要求逐次相等。重算旧批次时使用该批次对应的视觉代码。
- [结果关联](collect.py)在飞行结束后以采集时间匹配图像，以控制日志确认采用。送出候选和被控制使用分别计数。图像中断、被丢弃或没有有效几何都有独立记录。[审计](audit.py)按 session 和 revision 选取实际变换，用原始几何和控制站位重新求残差。无修正使用安装偏移，修正生效后不再叠加。计算误差核查数值实现，物理精度由真值和分辨率另评。
- [工作台](../workbench/README.md)可打开单轮记录，添加同条件另一策略为对照。检查跨校准时先选 `partial-line`，再跳至交接、应用、稳定和重获。相机按源帧显示检测、观测质量及历史辅助标记，帧详情中的 `track_confidence` 仅指图像关联依据。紫虚线是几何延长线。地图及曲线按实际控制时间绘制。

## 从空目录复跑

以下命令只用于开发机。原接口基准用原提交的 Python 入口和独立构建产物。当前栈由当前提交生成。两个阶段使用相同的标准实验，不改工作树中的标定或现场环境。输出目录由 `mktemp` 新建。

```bash
set -eo pipefail
root="$PWD"
v="$root/visual_simulation"
mkdir -p "$v/local"
d="$(mktemp -d "$v/local/line-XXXXXXXX")"
export ARDUPILOT_ROOT="${ARDUPILOT_ROOT:-$root/../ardupilot}"
unset VISUAL_SIM_STACK
py="$root/.venv/bin/python"
repeats="$v/experiments/line-repeats.yaml"

bash visual_simulation/build_sitl.sh d5b8a7c
old="$(realpath "$v/local/stack")"
git archive d5b8a7c visual_simulation | tar -xf - -C "$old"
git show 3bb9a12:visual_simulation/experiments/line-repeats.yaml > "$d/legacy.yaml"
(cd "$old" && VISUAL_SIM_STACK="$old" "$py" -m visual_simulation batch "$d/legacy.yaml" --output "$d/prior")
bash visual_simulation/build_sitl.sh HEAD
"$py" -m visual_simulation batch "$repeats" --output "$d/repeat"

"$py" -m visual_simulation.line.plan > "$d/pairs.yaml"
"$py" -m visual_simulation batch "$d/pairs.yaml" --output "$d/pairs"
"$py" -m visual_simulation batch "$v/experiments/line-faults.yaml" --output "$d/faults"
"$py" -m visual_simulation.line.compare --prior "$d/prior" --repeat "$d/repeat" \
  --faults "$d/faults" --output "$d/tables" "$d/pairs"
"$py" -m visual_simulation.line.plots "$d/tables" --partial "$d/pairs/partial-line"
"$py" -m visual_simulation.line.replay "$d/pairs/"{standard,field-tag,partial}-line
"$py" -m visual_simulation workbench --record "$d/pairs/partial-line"
```

可在 `line.plan` 后加场景名，如 `rebase partial positive negative`。输出目录必须独立。建议串行跑，减少多套 ROS 和渲染器对同一时钟窗口的竞争。复跑对照使用相同基准，分批输入时给 `line.compare` 传多个目录。同一轮的基准和候选不可混用其他场景、日期的配置或重复样本。

### 校正图像的补充试验

当前平台的 [13.22 m 三码直线](../experiments/tag13.yaml)使用 0.90 m 高度。按同一偏差和漂移分别跑不校准和逐点校准两对，显式启用校正，角点最大残余位移为 0.25 px。此项单列，和原镜头主对照分开。

```bash
"$py" -m visual_simulation.line.plan --input "$v/experiments/line-rectified.yaml" > "$d/rectified.yaml"
"$py" -m visual_simulation batch "$d/rectified.yaml" --output "$d/rectified"
```

## 读表

| 表 | 用途 |
| --- | --- |
| `baselines.csv` | 旧版与当前版直线重复值、物理单位和分辨率 |
| `pairs.csv` | 每组的全程 `route` 及包含局部判据的 `verdict`。出现任一局部超界优先列退化。缺少单侧样本在 `unpaired` 标出 |
| `regions.csv` | 实际可见、缺线、重获和逐航段样本数，各项双方实测值及等价界。位置为 m，动态量为 m/s 与 m/s² |
| `evidence.csv` | 任务完成、预检、图像与控制采用计数、重算误差、外推年龄、控制器收到的 raw 年龄和流间隔。视觉误差取真值可见胶带与估计直线在可见段中心的偏差、无向夹角 |
| `jobs.csv` | 实际 FIRST/NEXT、平移、旋转、相机所有权与恢复。仅 `inherited=True` 且 `verified=True` 有效证明继承。首点无历史，末点不恢复 |
| `phases.csv` | 应用前末秒、融合期和恢复首秒。横移按航段法向，参考先还原到物理轴。航向为度，横移取窗内相对起点的最大绝对变化，`ref_step_m` 取相邻有效样本间的最大水平位移，含纵向 |
| `faults.csv` | 故障批次的预期结果、相机开闭、校准中控制采纳数、是否恢复与继续推进 |
| `tracks.csv` | 绘图用的稀疏真值轨迹。横向正号为沿航段前进时的左侧。返程按新方向重新定号 |

区分 `raw_gap_max_ms`（传感器采样时间戳间隔）、`raw_publish_gap_max_ms`（模拟 Odin 发布间隔）和 `raw_publish_delay_*_ms`（从采样到发布的延迟）。`raw_arrival_age_*_ms` 取控制器发送给巡线进程的快照中最新回调的年龄。直线组没有该进程，留空。

对跟踪参考、EKF 位姿、校正里程计，分别比较源时间戳间隔 `*_gap_max_ms` 和工作台记录端的回调间隔 `*_arrival_gap_max_ms`。用 `*_gap_start_s` 回查发布或回调停顿开始的时间。时间戳均匀的消息也可能集中到达。记录端自身会受调度影响，不能仅凭这一列断定控制器也收到了迟到的数据。可以对照同次运行 `logs/onboard-control-diagnostics-*.log` 中的 `CONTROL_TIMING` 与 `CONTROL_OUTPUT`，分辨计算、发布和重取锁的耗时。
