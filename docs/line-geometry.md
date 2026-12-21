<!-- 巡线像素、原始 Odin 与航点参考的几何约定。 -->
# 巡线几何与缺线处理

下视黑线只约束当前航段横向位置和方向。沿线位置仍由里程计提供。实现分为[检测器](../line_follow/detector.py)、[几何估计](../line_follow/geometry.py)和[控制侧复核与限幅](../src/onboard_control/src/line_reference.cpp)。巡线不改航点、Odin 或 Tag 滑窗。

## 图像与位姿

机载和回放通过 [Vision](../line_follow/worker.py) 调用同一套算法。直接做几何实验时可只导入检测器与估计器，按采集时间依次调用。

```python
from line_follow.detector import Detector
from line_follow.geometry import Estimator

detector = Detector()
estimator = Estimator(K, D, T_fcu_camera)
for state in raw_states:
    estimator.push(state)
hints = estimator.predict(stamp_ns, gray.shape)
detection = detector.detect(gray, stamp_ns, **hints)
geometry, reason = estimator.update(detection)
```

`gray` 是原分辨率、未去畸变的单通道图像。K、D、光学系到 FCU 的齐次变换来自相同镜头和档位的 `correction/intrinsics.yaml` 与 `extrinsics.yaml`。强径向畸变会把直胶带投成弧线。先对 `Detection.support` 中实际观测到的胶带横截面中心去畸变并求交，再拟合地面线。每帧至多处理 192 个点，无需整图重采样。只有端点的旧材料仍可回放，直接使用拟合线端点可能产生系统偏差。手机视频缺少对应的外参、离地高度和同步位姿，只用于视觉测试。

状态字段见 [encode](../src/onboard_control/src/line_worker.cpp)。`stamp_ns` 为采集时间。保留最近 64 个不同源戳的 raw FCU 位姿，按[原有校准采样规则](../src/correction_native/src/odometry.cpp)选择一条时间轴。

- 若最近的 `raw_ns` 与采集时间相差不超过 5 s，仅允许按源戳同步，最近样本相差须在 20 ms 以内。即使包刚收到也不能接受过期源戳。
- Odin 使用设备开机时钟等不同纪元时，仅按 `raw_arrival_ns` 即原始里程计回调的本机接收时间同步，最近样本相差须在 30 ms 以内。控制循环重复发送同一 raw 不会刷新它的时间。

包围采集时刻的两帧间隔在上述限值两倍以内时，对位置做线性插值，对 xyzw 四元数做同半球归一化插值，否则取满足限值的最近一帧。`time_source` 标明 `header` 或 `arrival_history`，`sync_delta_ms` 只度量采集时刻与最近支撑样本的时间差。接收时钟无法消除传感器、USB 和软件输送延迟。缺少同步位姿、变换未知或图像过期时 `predict` 抛出 `ValueError`，调用方报告原因并跳过本帧。

raw 给出的是 FCU 中心，已含 Odin 安装补偿。相机在 raw 中的位置和光轴由完整机体姿态及相机外参计算。地面近似为局部水平面，`ground_z` 是该平面在本地控制坐标中的高度，默认 0，raw 平面高度始终为 `ground_z - origin[2]`。相机离地高度随位姿改变。光线与地面求交得到 raw XY。反向投影时用 15 mm 胶带在局部法向的投影宽度约束检测，并检查画内预测点能否反算回同一位置，避免镜头多项式在标定视场外回折。

## 历史与参考

按[生产 extnav 约定](../correction_service/extnav_patch/README.md)，无修正时任务点为 `raw + b`，有效修正时水平点为 `Rz · raw + t`，方向只乘旋转。几何模块将当前航段反变换到 raw 检查观测，控制侧再将可信几何按当前 revision 表达回任务系。沿线站位只用于选取横向误差的计算截面。

- 进入航段或重获时需要两次位置、方向和宽度相符的连续观测。短片段也可定位横向位置。历史按 raw 中沿程每 7.5 cm 一格合并，最多保留 64 格，降低悬停重复观测的权重。拟合中减小局部弯曲处的影响，横向锚点靠近最新观测。
- 方向可信度和位置可信度分开。方向需至少 0.45 m 空间跨度及足够小的拟合误差。移动中的局部视野可以共同提供跨度。已有可信方向后，短片段只贡献中心位置，防止重获时的局部弯曲立即旋转历史方向。方向不确定性估计为 `√2 × max(胶带半宽, 横向残差 RMS) / 跨度`，保留 0.006 rad 下限。缺少方向证据时使用航段方向，按 0.09 rad 估计外推风险。这些是工程门限，尚无实测统计置信区间。
- `update` 只返回新通过的 raw 几何或 `None`，同时提供原因。缺线时控制侧用最新位置、原航段及最后可靠几何重算误差。C++ 以当前 raw XY 到最近可靠观测时 FCU 原始 XY 的直线位移评估外推距离，另行累计实际航程用于记录。外推距离与方向不确定性的乘积增大时减小权重，达到 0.16 m 时丢弃。静止等待不会单独导致失效。新帧 120 ms 有效期不用于历史。
- 机载设 `require_ack=True`，至多暂存 8 个候选快照，依据 C++ 回传的 `seed.stamp_ns` 提交历史。离线无消费端时默认立即提交。按生产路径复现丢帧、拒绝或交接时，需同样回放控制侧实际回传的 `seed`。切换任务、航段、会话或 revision 时，清空队列和未采纳结果，只恢复控制侧确认可继承的 raw 几何，不继承上一航段的横向补偿量。
- [短时图像跟踪](line-detection.md)与 raw 几何分别计分。每次预测都按采集位姿重新投影。短时分数与几何一起等待控制器确认，仅独立检出的长而清晰的观测可以续分。跨航段重置，缺图按采集时钟衰减，位移与方向不确定度乘积达到一条带宽时不参与消歧。缺线期间仍可保留满足空间条件的 raw 几何。

运行 `bash tests/run.sh --tests tests/waypoints/test_line_geometry.py` 可复现已知姿态和原始像素到几何的验证。控制侧误差符号、校准残差、限幅和原航点收敛另见 [C++ 测试](../src/onboard_control/test/test_line_reference.cpp)。几何数值回投不包含相机标定误差、真实定位漂移或飞行闭环误差。
