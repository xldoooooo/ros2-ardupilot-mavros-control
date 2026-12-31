# 坐标、采样和记录约定 v1

从[入口](README.md)生成一份 `sample` 后即可运行本页例子。样例与闭环记录保留三种边界。生成器掌握真值，算法消费图像和可部署观测，评价器在实验外用独立真值评分。生产校准节点只收到 ROS 图像、raw、服务配置及原有协议消息。

实飞日志回放按估计轨迹生成虚拟图像，没有独立真值或闭环控制。参见[航次导入](examples.md)。

## 坐标和安装

世界右手 ENU，单位 m。地面 `z=ground_z`。现场 Tag 0 中心为 (0, 0, 0)，+X 向 Tag 2，面朝 +X 时 +Y 在左。SITL Home 与世界水平原点重合，朝向东，仿真器地面高度加 `ground_z`。FCU 静置时中心仍高出地面约 0.10 m，不以首帧高度归零。机头航向自 +X 向 +Y 为正。机体轴为 FLU，位姿统一为 `[x,y,z,roll,pitch,yaw]`，角度 rad，旋转从机体系到世界系。配置中的 `yaw_deg`、Odin 误差第三项和图形界面角度为度，`sample.pose` 按位姿格式用 rad。

- [coordinates.py](coordinates.py) 将 FDM 的 NED 位置与速度映射为 `(E,N,-D)`。FRD 角速度换为 `(wx,-wy,-wz)`。解原始 `wxyz` 四元数，取 `(roll,-pitch,π/2-heading)`，航向归一到 [−π,π)。ROS 四元数顺序为 `xyzw`。相机按[几何说明](geometry.md)从 FCU 中心应用一次安装矩阵，光学轴依次向右、下、前。
- 模拟 Odin 直接输出 FCU 中心的 `odom ← fcu`。速度为世界速度左乘机体旋转的逆，角速度为机体系值。驱动已处理安装，模拟器桥接的安装角均为 0，沿用翻新机 0° 俯仰。静态原点偏移 `b=(0.085,−0.0315,0.060) m` 沿世界轴表达，不跟随机身旋转。
- 记真值为 `p`，偏差为 `(d,φ)`。水平 `raw=R(φ)p+d−b`，`raw.z=p.z−b.z`，`raw.yaw=p.yaw+φ`。本地定位 `local=raw+b`。启用变换 `(t,θ)` 后，水平 `corrected=R(θ)raw+t`，航向加 θ，`corrected.z=raw.z`。送给 MAVROS 的 `extnav` 在未修正时取 local，在有修正时取 corrected 的 XY 和 `raw.z+b.z`。有效的零变换仍是一次修正。
- 同帧理想变换为 `θ=−φ`，`t=R(−φ)(b−d)`。例如本地横向高 0.20 m 时，理想平移是 `(0.085,−0.2315) m`。随时间变化的漂移以应用时最近生成样本的 `bias` 为准。平移不作用于方向。corrected 里程计的 twist 仍按机体表达，`/extnav/velocity_fcu` 把线速度和角速度旋转至 odom。参见[生产约定](../correction_service/extnav_patch/README.md)。

## 时钟和缺测

`manifest.started_ns` 是生成记录的主机时间。实飞轨迹以该航次的飞控 `ARM` 开始时间为零点。统一横轴 `t` 单位 s。`sample` 的时间是从原点按 100 Hz 生成的解析时间，虚拟交付也用这条时间轴。`sitl` 按 Unix 系统时钟记录 ROS 时间，另保留原生仿真时钟。`stamp_ns` 表示源报出的时间，`arrival_ns` 表示接入点观察时间，`output_ns` 表示算法输出时间。实际链路的 DDS 接收、工作线程处理和相机传输并非同一阶段。

| 时间来源 | 保留与对齐方式 |
| --- | --- |
| 飞控日志 | `clock=fcu_log`，`t=(TimeUS-start_us)/10⁶`。保留原始 `source_us`。位姿的 `stamp_ns` 和 `arrival_ns` 均为日志时刻，表示记录可用，不代表现场接收测量。虚拟图像采样取该位姿时间，延迟和时钟偏差来自相机模型 |
| ArduPilot 动力学 | [tap.py](sitl/tap.py) 取 JSON Master 旁路报文，记录原始 `source_s`、序号、接收 Unix ns。仿真步长约 833 µs，每三步采一条。闭环不采用该通道的 PWM，要求读回 `SIM_JSON_MASTER=0` |
| [SampleClock](sitl/clock.py) | 先估计至少 150 ms 的相位，保留 0.5 s 滚动窗口。每 50 ms 取 `接收时刻−源时刻` 中位数，每步相位调整不超过源间隔的 10%。跳过倒退和重复源戳，用同一原生时刻分别拟合系统时间和单调时间。`stamp_ns` 属于 ROS 系统时间，`sample_mono_ns` 用于排队，动力学接收端的 `monotonic_ns` 用于核对时钟。系统时间回拨会写入 `clock_step`，跨段不直接相减系统时间戳。突发到达时部分估计采样戳可略晚于接收戳 |
| SIM_STATE | 无源采样时间，`sample_ns=null`。只用接收时间统计传输。离线在 ±250 ms 内按四元数、速度、角速度唯一配对运动样本，舍去静止和歧义匹配。位置保留给独立误差核算 |
| 虚拟图像 | `sample_ns` 为物理曝光时刻，`t` 以此为准。`stamp_ns` 可另注入时钟偏差。`delay_s` 是目标交付延迟，闭环实际延迟 `latency_s=(arrival_mono_ns−sample_mono_ns)×10⁻⁹`，旧记录保留原有系统时间差。闭环取完成编码、调度后的实际发布时刻，另记 `subscribed` 表示当时有无订阅者 |
| raw / corrected / extnav | raw 保存源采样和实际交付时刻，闭环在发布端同时取系统和单调时刻 `arrival_ns`、`arrival_mono_ns`。桥的 corrected 及 vision 保留原始源戳。`aux_pose` 和 `aux_velocity` 使用桥的辅助发布时间，不能替代源戳 |
| EKF、控制及事件 | MAVROS 用其 ROS Header，参考与控制取同一 `TrackingSample` 的源戳和序列号。服务日志取日志内时区时间，融合诊断取 `event_ns`。阶段时刻描述观测到的状态，不倒推状态机内部切换时刻。`status` 和由它产生的校准事件共用 `arrival_mono_ns`，可跨主机校时核对两次状态边沿的间隔 |

[Recording](recording.py) 增量读取完整 JSON 行，未写完的末行留给下次刷新。每个流按 `t` 稳定排序，同戳查最后到达的完整行。`at` 仅回看，默认最老 250 ms，`valid=false` 切断连续性。位置与航向评分只在真值覆盖内插值，左右真值各不超过 20 ms，航向先展开，误差再绕回。修正、ACK、状态和控制跳变不做平滑。缺测或证据不全写 `null`、空列或缺项，曲线留白。标识符 0 可以是有效的 Tag ID。

工作台按时间或有向航段对齐。进度为参考在原有有向航段上的投影，检查航点顺序及两端坐标，匹配 B 首次达到该进度的时刻。重复悬停期间用时间或事件核对更合适。`sample` 采用解析轨迹，不伪造飞控估计、控制或服务状态。

## 记录结构

| 文件或数据流 | 主要内容 |
| --- | --- |
| `manifest.json` | `schema=1`、模式、种子、状态、运行时间、场景、物理镜头 `camera`、输出投影 `image_camera`、算法标定 `calibration`、扰动、纹理 SHA256、代码提交和 Python 内容哈希、复现命令。闭环另存运行栈版本、启动命令、二进制哈希与飞前核验 |
| `scene.yaml`、`camera.yaml`、`calibration.yaml`、`experiment.yaml` | 图像分辨率须匹配。去畸变时 `calibration.yaml` 写入算法所用的零 D，若原始标定有差异，额外保存 `sensor_calibration.yaml` 供复现。纹理按相对路径引用，`changed_assets()` 可查缺件和哈希变化。移动后用新目录的四份快照重跑，保留同版素材 |
| `timeline.jsonl`、`frames/` | 每行有 `stream` 与 `t`。图像单独保存，`frames` 行记录帧号、编码、尺寸、标定、是否已去畸变 `rectified`、时间和渲染耗时。`drops` 标记模型丢帧、渲染忙或结束未交付，`missed` 表示跳过的时隙。帧号从 1 开始，可不连续 |
| `track.csv` | 实飞轨迹的全采样率飞控时间、相对时间、主 EKF 通道、ENU 位置和速度、FLU 姿态。航次编号、源文件哈希和范围见 `manifest.flight` |
| `truth`、`raw`、`corrected`、`extnav`、`ekf`、`reference` | 位姿、可用速度及时间。`raw.bias` 是生成偏差，`raw.error` 是实际本地误差，含旋转引起的位置项。`reference` 有序号、目标航点、进度和是否处于校准。`control` 存同周期位置、姿态、推力、期望姿态、加速度和 DOB |
| `frames.annotations` | 物理视场、多边形裁切、Tag 角点、坐标轴、遮挡率。`lines` 存地面及输出像面可见中心线、宽度、长度和源索引。几何可见性不能保证成像后可辨识 |
| `results`、`events` | 每张实际处理图像的检测结果与采样决策，含输出时刻和源帧。事件记录阶段、原始说明、job、session、revision、窗口与机载指令。重复同类检测事件只取首次，逐帧详情见 `results` |
| `matches`、`synchronization.csv` | 读取生产日志的 `sample_accepted`，导出采纳帧、曝光、报文源戳和原配对差值。仅当使用 header 且 `图像戳 ± 绝对差值` 唯一命中有效 raw 时还原 raw 源戳。歧义、缺测或回退到接收时间时对应列留空。CSV 保留 raw 减曝光的符号，汇总取绝对值并报告未解算数 |
| `correction`、`service`、`status` | 完整状态流。当前 session / revision / valid 与 `final_session / final_revision / final_valid / final_available` 分开。`window_revision` 是服务窗口修订号，与 extnav 修订号无关 |
| `precheck`、`channel` | [自动寻码](search/README.md)预检测按采集时间与源帧关联，保留目标、航段令牌、是否在有效视野内及错误。`status` 另存机载寻码阶段、偏移和策略回读。模拟遇障悬停时，`channel` 记录每次 CHECK_LINE 起终点与应答 |
| `config/`、`service/`、`logs/`、`sitl/`、`controller.json` | 实验独立配置和原始证据。[journal.py](journal.py) 合并服务日志与机载诊断，回放和复算时保留这些目录。`metrics.json` 可由同一记录重算 |
| `batch.json`、`plan.json` | 各例终态、返回码、错误和观测证据，另存批计划。`expect` 指定预期终态，`reason` 为允许的报错子串或其列表，`check` 精确比对记录到的事件计数、检测 ID 或作业终态。计数 0 表示未观察到 |

## 接入算法

[frames.inputs](frames.py) 按交付时间而非文件名回放。丢弃重复、倒序图像源戳。仅从截至交付时已到达的样本中选最接近图像源戳的 raw、extnav 和 EKF，默认 ±20 ms，显式中断阻止跨区间配对。帧龄大于 200 ms 时给出 `expired_frame`，缺少配对时给出 `no_synchronized_odometry`，图像仍可检查。现有 Tag 链路直接用生产调度器、原生同步和质量门限，离线样例不替代其判定。

`FrameInput` 只给 BGR 图像、原编码与尺寸、帧号、源时钟、采样和到达时间、畸变状态、算法标定、观测及有效性、按原点换算的 `local_z_m` 和配置表 `configured_tags`。缺测观测为 `None`。不传真实相机、场景、真值、投影标签或注入参数。算法侧只持有这个对象。以下例子对接[平均亮度示例](example.py)，也可用 `replay` 一次输出到新 JSONL。

```python
from visual_simulation.recording import Recording
from visual_simulation.frames import inputs
from visual_simulation.example import observe

record = Recording("visual_simulation/local/demo/broken")
frame = next(inputs(record))
print(frame.frame, frame.stamp_ns, frame.local_z_m)
print(observe(frame))
```

`result(frame, output_ns, kind, estimate, quality, reason)` 关联源帧、时间戳和时钟。`kind` 是字符串，`estimate` 为对象，`quality` 记录置信度或质量指标，有 `reason` 时为无效。离线例子的 `clock=replay_system` 是回放执行时的时钟，不能与历史采集时间相减估计处理延迟。工作台读取旁置结果会校验帧号和源戳。一般类型可提供 `estimate.label`，详情保留全部字段。新增可视化只改 [image_view.py](workbench/image_view.py)。生产 Tag 返回 ID、Tag 到相机的测量矩阵、角点、轴和重投影，`valid` 表示该帧通过实际采样条件。

## 动态工厂的源时钟

草莓 SITL 记录在 `timeline.jsonl` 增加 `drive`。每个 1/60 秒源时段取首个可用 FDM 样本，`t` 为记录秒，`source_s` 为物理源秒。姿态为 ENU 米、弧度，四个电机按输出号排列。优先读取 `rpm`，其次用 `outputs` 的 PWM 微秒值估计，均没有时按高度和可用的解锁状态估计。旧记录只用自身姿态，界面标明估算或缺失。

两相机各自消化曝光前的全部源行，物理步长为 1/120 s。动态 EGL 的 `frames` 和 `media/gimbal.jsonl` 存 `plant_source_s`、`motor_source`、`phase_rad`、`rpm`、`max_bend_m`、`physics_ms`、`shadow_ms`。渲染总时长包含阴影。下视原有 `render_s` 从实际生成开始计至 JPEG 完成，包含并行编码交接等待 `encode_wait_s`。这些字段供观察和核对，算法仍接收原图及既有相机信息。暂停不推进，倒退时恢复检查点并按源顺序积分。见[模型和验证](factory/physics.md)。

## UE 观察与曝光

[状态包](ue/bridge.md)沿用上述 ENU、FLU 和秒。仅 UE 接收端以 `S=diag(1,-1,1)` 换手，位置转成 `100 S p` 厘米，姿态为 `S Rz(yaw) Ry(pitch) Rx(roll) S`。每个桨绕自身枢轴转过负的源相位，绝对相位已经含旋向。UV1 的局部器官号加实例起始号，权重乘以位移和一阶扭转之和，最后反射 Y 并转厘米。每帧清空未列出的器官。相邻曝光间的物理输入仍依次求解。

观察窗允许暂停、倍速和向后跳转。科研镜头单独取曝光姿态和源帧号，`plant_source_s` 是曝光前最后一次有效求解的物理时刻。Qt 合并未发出的显示快照不影响科研采样。无标签资料包使用富阳编号，建德需单独生成。没有实时时标的截图只做成像评价。

下视用 refresh 去畸变内外参、零残差，主点从 OpenCV 像素中心换算至 UE 光栅时加半像素。云台独立调平，焦距按横向 70° 和 1920 像素计算。两路曝光均隐藏机体，使用独立视图和手动曝光，不共享图像。回包是小端 `uint32 frame, uint32 size` 和一张完整 JPEG，同一连接按请求应答，必须校验帧号和尺寸。感知只收到原图和已有标定，真值只用于渲染和[事后评价](ue/optics.md)。UE 时长取同机单调时钟，禁止用两机墙钟相减代替延迟。

## 扰动和评价的接入点

- [experiment.py](experiment.py) 定义默认值与输入校验。`odin.bias`、`drift_s`、`drift_m`、`turn_rad`、`noise` 均为水平两项与航向一项，分别对应常偏、每秒、每米、每弧度累计转角及高斯标准差。`jumps` 每项为 `[时刻, dx, dy, yaw_deg]`，`outages` 用左闭右开区间。闭环按 FDM 源秒调度。位置漂移与机体系速度独立，跳变不会构造虚假速度脉冲。
- `video.fps_changes` 按 `[源秒, Hz]` 排序。`delay_s`、均匀 `jitter_s`、`drop`、`clock_offset_s` 及 `effects` 只作用于图像。随机流与 Odin 独立。`shove` 为 `[左向加速度 m/s², 时长 s, 触发后等待 s]`，由 SITL 机体系受力参数施加。空白保持组从首点保持触发，校准组从首次变换生效触发。
- [extensions.py](extensions.py) 的 `periodic_bias` 经 [sensors.py](sensors.py) 的 `odin.wave` 启用。`cross_track` 经 [metrics.py](metrics.py) 的 `metrics: [cross_track]` 启用，对有向有限线段计算真实位置距离 P95，可从原记录独立复算。移除两个选项即恢复原基线。[公开计划](experiments/offline.yaml) 和[传感器测试](../tests/visual_simulation/test_experiment.py)给出完整样例。
- [phases.py](phases.py) 独立核对修正和滑窗。`identity_matched` 要求观察到有效新样本且 session 与 revision 同时匹配。`fused` 只认机载明确上报。当前变换、样本身份、服务 ACK、融合与航段切换各有独立时间。机载状态约 10 Hz，可能晚于航段指令。`stable` 取独立确认后的最后一个 100 Hz 校准参考样本。只有 ACK 时融合耗时未知。
- `physical_anchor` 对齐同周期参考和机载位置，用 `p真+R(ψ真−ψ机载)(p参考−p机载)` 换到物理基准。`hover.physical` 统计从应用到最后校准参考的真实位移、转角和水平速度。`approach_reference` 取进入校准前最后一个绝对目标，`waypoints.truth` 取航段结束真值。`invariants` 以完全相同的 raw 源戳核对，应用状态变更落于观测和输出之间时记为 `ambiguous`。
- [comparison.py](comparison.py) 对相同航点的记录比较终点误差和保持峰值。按模式、场景、镜头、有效标定、实验配置和种子分组，纹理取记录中的内容哈希，移动素材或使用标定快照复跑不改变组别。单记录经验空间预算为最高水平速度乘以「真值接收相位绝对差 P95 加一个真值周期」再加 1 µm，姿态用最高角速度及 2 µrad。两条预算相加并加上各配置重复运行的全距。低于或等于该值、路线不同或证据不足时输出「无法判定」。它用于保守筛选，不代表统计显著性或实地精度。
