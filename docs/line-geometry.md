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

## 持续修正和误跟恢复

仅适用于沿航段延伸的直线。局部估计仍逐帧工作。长期保存的是已确认位置处的 raw 点和方向 `anchor`，只在本任务的共线航段内继承。它随控制器采纳的几何一起提交，诊断记录为 `raw_anchor` 和 `raw_anchor_direction`。更新时须同时部署 Python 几何模块和机载原生程序。

1. 将独立检出的胶带换算到采集时飞机所在的沿程截面。质量至少 0.75、单帧跨度至少 0.45 m 才参与，依赖历史消歧的帧、预测、短片段和控制输出都不计入。相邻确认间隔最多 350 ms，每前进 7.5 cm 最多留一票，最多 40 票。悬停只维持连续性。
2. 至少 5 票且前进 1.2 m 后拟合直线。横向残差 RMS 至多 7.5 mm，斜率绝对值至多 0.12，拟合的横向变化速率至多 0.13 m/s。低速条件作用于实测线的位置，避免把已经限速的控制输出当作可信证据。未满足时不推进长期锚点。普通捕获限原航段两侧 0.45 m，已有锚点后按确认直线检查距离，并继续检查局部延长线。
3. 遇到与历史冲突的候选时取消局部搜索优先权，全图独立复核。尚未确认的跟踪需至少 0.45 m 连续新证据才能切换。已有长期锚点时需 2.4 m，且新线在普通捕获范围内、比原预测更接近原航段至少两条带宽。切换丢弃旧拟合，重新累计。两条外观相同且长距离平行的胶带仍有歧义，靠近航段只是选择依据，无法保证判出真实主线。
4. 控制端每周期按当前变换重投影。同侧已确认的横向位移可以扩展 0.22 m 的临时修正范围，总目标不超过 1.30 m。方向外推仍限 ±0.16 m。在大偏移下按斜率与纵向速度估算交点的横向速度，按相对速度制动，保留原有横向速度、加速度和加加速度限制。
5. 进近时，扣除到点容差与原有 0.85 m 渐退段后，用剩余距离除以本段已达到的纵向峰值速度，按 0.13 m/s 预留横移回正时间。阶跃参考按实际站位估算，速度分母至少 1 m/s。到点仍要求附加量归零。共线折返从零重新接入。建系角误差很大时，原航点会远离黑线，末端不能同时满足贴线与原航点验收。

## 验证

运行 `bash tests/run.sh --tests tests/waypoints/test_line_geometry.py` 可复现已知姿态和原始像素到几何的验证。控制侧误差符号、校准残差、限幅和原航点收敛另见 [C++ 测试](../src/onboard_control/test/test_line_reference.cpp)。几何数值回投不包含相机标定误差、真实定位漂移或飞行闭环误差。

按[本机仿真说明](../visual_simulation/line/README.md)准备隔离环境和场地素材后，用同一份[实验计划](../visual_simulation/experiments/line-continuity.yaml)分别构建旧版与待测版。每次使用独立输出目录。

```bash
bash visual_simulation/build_sitl.sh HEAD
.venv/bin/python -m visual_simulation batch visual_simulation/experiments/line-continuity.yaml --output visual_simulation/local/continuity-current
```

比较正负 5°、缺线和场地 5.65° 的去返程真值横向误差时，应单列回原航点的区间。`wrong` 和 `locked` 用偏移 15 cm 的短、长假线初始化，查诊断中“重新确认直线”的站位及随后真值航迹。`small`、`empty`、`broken` 和 `tag-rebase` 用于核对平移、无线、断线和校准换基。
