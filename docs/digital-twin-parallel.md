# P11 离线轨迹对照

[平行仿真方案](digital-twin.md)先用两份独立记录复核时间、坐标和输入条件。[比较器](../visual_simulation/twin/parallel.py)只读已结束的记录，无需启动 ROS、飞控、UE 或相机。**实飞 BIN 和地面站快照均为估计。SITL 的动力学真值仅描述该次虚拟飞行。跨航次差值不能证明实机绝对定位精度或根因。**

## 比较同一批提交的两次隔离飞行

在仓库根目录运行。A 和 B 分别指向包含 `manifest.json`、`timeline.jsonl` 的记录目录。应先核对两侧的场地、实发航线、起始位置与速度、传感器、机型、控制器版本、扰动、种子和最终回执。切换单一因素时保留其余输入，并重复采集。

```bash
.venv/bin/python -B -m visual_simulation.twin.parallel "$A" "$B" \
  --execution 1 --out visual_simulation/local/compare-event
.venv/bin/python -B -m visual_simulation.twin.parallel "$A" "$B" \
  --execution 1 --align progress --out visual_simulation/local/compare-progress
```

| 对齐方式 | 配对依据与边界 |
| --- | --- |
| `event` 默认 | 按第 N 次实际 `submitted` 事件对齐记录秒。每侧截止该次最后一条有效航点参考，较短一侧尾部留空。可看到指令受理和起动延迟的差别。 |
| `progress` | 沿 A 的时间网格取参考。在同一执行序号、同方向航段查 B 首次到达该参考进度的时刻。首目标缺少共同起点，纯垂直段无水平入向，停留与重复进度单独计数。这个视图不衡量快慢。 |
| `anchors` | 指定 A、B 各自的时间锚点、B 到 A 的刚体变换及证据说明。仅校正时间偏移，无法由一对锚点辨识时钟漂移。任务同一性与现场配准需另行核验。 |

前两种方式按[现有航段索引](../visual_simulation/metrics.py)核对实际提交顺序、航点和场景。地面站执行副本可能与模板航点完全不同。缺失提交、场地或航线不符、任务明确失败、地图坐标未经转换时拒绝自动配对。报告保留配置摘要、版本差异、两侧锚点位姿与速度。缺失唯一成功回执时会给出警告。

## 比较两次任务的视觉检测

先分别按 [P10 视频对照](digital-twin-video.md)选择 A、B 的同一镜头，覆盖各自的任务执行区间。两次采集起点和启动耗时可能不同，不能用相同图片序号直接配对。把两份对照结果目录作为 `VIDEO_A`、`VIDEO_B`。

```bash
.venv/bin/python -B -m visual_simulation.twin.parallel "$A" "$B" \
  --execution 1 --vision "$VIDEO_A" "$VIDEO_B" \
  --out visual_simulation/local/compare-vision
```

仅支持按提交事件对齐的两次完整 SITL 任务。校验原始 manifest 与检测明细摘要、镜头、装配、图像标定和位姿依据。两侧分别以实际曝光所在的记录秒减去本次任务提交秒，互为最近且时差不超过较短帧周期的一半才配对。等距时不选边，缺曝光、缺匹配依据和原图不可用时单独统计。

`summary.json` 的 `vision` 保存配对双方的序号、原曝光戳、任务内时间、检出的 Tag 与面板编号、巡线状态和时间差。未配对与拒配各自计数。两侧都未发现目标时标为 `both_empty`。两次检测不同可能来自位姿、时序、遮挡或成像差异。检出一致也不能证明视觉算法正确。

## 带时空依据的跨源比较

示例中 A 是实飞 BIN，B 是已结束的 SITL。先用已有事件、独立测量及[配准结果](../visual_simulation/twin/registration.py)确定锚点。显式填入平移米数、绕 +Z 的偏航角度和依据说明，即使变换为单位阵也要说明来源。不要用拟合该段轨迹的结果验证同一段的精度。

```bash
.venv/bin/python -B -m visual_simulation.twin.parallel "$BIN" "$B" --flight-a 1 \
  --align anchors --anchors "$T_A" "$T_B" --b-to-a "$X" "$Y" "$Z" "$YAW_DEG" \
  --basis "$BASIS" --duration-s 10 --out visual_simulation/local/compare-relative
```

| 输入 | 原始时间轴 | 位置来源 |
| --- | --- | --- |
| BIN 或实飞导入记录 | 相对本航次 ARM 的日志秒，第一条 EKF 可能晚于零点。`--flight-a` 和 `--flight-b` 只用于原始 BIN，航次从 1 开始 | 主 EKF 的 FCU 中心估计，按原始通道切段 |
| 地面站 `telemetry.jsonl` | 首个有效状态源戳为零，精确纳秒先相减再转秒 | 每个有效快照取最新原始状态，去重并跳过失效，保留接收时间。不同会话、定位系、地图及源时钟回拨需分别提供记录 |
| SITL 或脚本记录 | [记录契约](../visual_simulation/contract.md)的原始 `t`。SITL 另保留原生 FDM `source_s` | 分别为动力学真值和脚本轨迹。脚本没有实飞估计证据 |

接口 `compare(A, B, ...)` 返回摘要和逐行数据，参数名用下划线。Python 的 `b_to_a` 传 `Alignment((x, y, z), yaw_rad)`，角度用**弧度**。快照由 [Replay.station_samples()](../visual_simulation/twin/replay.py) 读取，不使用显示延迟或末帧保持值。

## 看懂输出

默认只向标准输出写 JSON。指定 `--out` 后按[容量规则](../visual_simulation/storage.md)预留两份结果的编码字节，在 `visual_simulation/local/` 下新建目录，不覆盖已有目录或写入原记录。无任何配对时 CLI 仍保留空缺证据，返回码为 2。

- `summary.json` 保存输入及 CSV 摘要、来源、坐标、时钟、分段数、对齐条件和警告。`coverage` 为匹配数除以请求网格点数。各指标按自己的有效数统计，均值带符号，分位数和极值取绝对值，`rms` 为均方根。没有样本时为 `null`。
- `pairs.csv` 记录每对原始记录秒、两侧插值端点源戳、比例、定位段和缺测原因。默认 `--step-s 0.05` 仅为分析网格。真值插值要求左右各不超过 20 ms，较慢估计的区间上限为实测中位周期加 20 ms。沿用回放的失效、重定位与换通道切段。超界留空，不外推。
- 位姿统一到 A 的右手 ENU、机体 FLU。差值为变换后的 B 减 A，`along_m` 沿有向航段前进为正，`left_m` 向航段左侧为正。`attitude_deg` 取最短四元数夹角，`yaw_deg` 回绕到 ±180°。`velocity_m_s`、`acceleration_m_s2` 为向量差的模。加速度取两侧各自时间轴上前后半步的速度中心差分，缺邻点时留空，不能当作加速度计读数。
- 前缀 `a_` 和 `b_` 分别表示本侧证据。`reference_m` 比较本侧真值与控制参考的名义坐标距离。`tracking_m` 来自同周期控制器位置与参考，或同一地面状态内的估计与参考。`ekf_xy_m` 为本侧 EKF 对同侧真值的水平残差。`drift_xy_m` 为相对连续段首个残差向量的变化量，缺测后重新起算，也可能包含校准切换的影响。
- 有任务证据时复用[校准阶段复核](../visual_simulation/phases.py)，列出 Tag、处理和采纳数、修正前残差。只有观测到匹配身份与融合确认才列出稳定后残差。没有独立可见帧标注，不能由采纳数推算检出率。

动力学反标需要额外的受控激励、准确质量、推力与转速观测，区分传感器偏置、时延及风扰，再用独立航次验证。异常和预测模型需有标签及留出集。当前工具不估计这些参数，不给控制链写入任何结果。
