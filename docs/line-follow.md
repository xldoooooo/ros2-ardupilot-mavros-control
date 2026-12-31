<!-- 巡线任务的使用方法、降级路径与验证入口。 -->
# 巡线航点策略

巡线根据可靠直线调整当前任务的水平参考和到点位置。适用于近似平地、已知宽度的黑胶带与航段共线的场景。可以从任何位置开始或结束，允许分段、局部轻微弯曲或完全缺失。全程没有可靠观测时沿用原航点。已确认直线后，短时缺线仍可沿该直线到点。不会转向找线、选择岔路或从胶带估计纵向位置。

## 使用和兼容性

1. 分别在机载端和地面站重建 [guided_interfaces](../src/guided_interfaces/) 和对应消费者。飞行接口为 3.12。保留直线 0、自主避障 1、遇障悬停 2，增加巡线 3。地面端核对本地 ControlStatus、FlightCommand、ExecuteWaypoints 的字段和常量，校验在线状态、服务及机载明确上报的 `line_follow_protocol=1`，两个请求均带同一能力值。旧端、混用生成物和私有同值枚举不能证明兼容。
2. 在地面站航点面板选择「巡线」和[跟踪模式](README-manual.md#航点跟踪模式)。默认轨迹跟踪，路径跟随根据扣除上一拍视觉偏移后的实测位置计算进度，两者共用视觉纠偏、运动保护和修正后的到点检查。运动保护默认仅监测，正式启用后可限制追赶和制动，巡线基准失效仍中止任务。起飞前配置与任务提交受原有飞行锁保护。只需原有定位和通信保护正常即可按直线运行，不需要点云、避障规划器或 Tag 服务。实机解锁、起飞仅限用户手动执行。
3. 有校准点时按[航点 Tag 工作流](tag-waypoint-workflow.md)准备已知 Tag 和滑窗，限定 odom 绝对坐标。无校准点时沿用原坐标准入。机载以实际换算后的 FCU local 航点工作，首段从接管位置指向第一个目标，之后使用相邻原航点。无水平长度的段不估计线方向。
4. 阅读状态中的巡线提示。协议兼容但视觉不可用时任务可继续，仍须检查原定位和飞行保护。带校准点时，必需的校准失败仍走原保护。缺线、相机故障、等待基准和 Tag 暂停分别显示。

## 巡线参数

修改机载工作区所选档案的 `config/aircraft/<AIRCRAFT_ID>/line_follow.yaml`。以 [uav002](../config/aircraft/uav002/line_follow.yaml) 为例，使用 25 mm 或 48 mm 胶带时只需将 `tape_width_mm` 改成 25 或 48。一次任务使用一种宽度。请在任务开始前设置，视觉进程启动时读取，校准不重启进程。

| 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `tape_width_mm` | 15 | 实物宽度，单位 mm。用于图像投影、几何复核和控制侧局部修正死区 |
| `processing_rate_hz` | 15 | 选择最新帧的频率，单位 Hz。降低频率会减少短线确认机会，过高可能增加丢帧 |
| `image_scale` | 0.25 | 候选搜索的边长比例，范围 (0, 1]。细线可自动提高采样率 |
| `roi_enabled` | true | 优先在预测位置附近搜索，关闭后每次从全图开始 |

旧档案缺文件时记警告并使用默认值。省略的字段使用默认值。无法解析、未知字段或非法数值会报告巡线视觉不可用。相机参数仍由 `correction/` 管理，地面基准由控制器管理。带宽增加不会放宽中心线拟合残差、帧龄或运动限幅。

首次确认和断线后重获需要两次相符的观测，采集时间间隔必须在 0 到 350 ms 之间（不含 0，含 350 ms）。`processing_rate_hz` 接受有限正数，若均匀选帧只有 2.85 Hz，间隔约 351 ms，即使每帧都检出胶带也无法确认。控制侧根据实际收到的有效帧时间戳提示间隔过长，保持原有缺线降级，重新连续观测后提示消失。见[连续观测测试](../tests/waypoints/test_line_worker.py)。

更新此功能时一并部署 `line_follow/`、对应的 YAML 并重建机载 `onboard_control`。更新后单改参数无需重编。隔离 SITL 使用构建工作区的 `simulation/line_follow.yaml`，在 manifest 保存生效值。场景中的实物宽度独立设置，离线复放读取记录值，旧记录沿用默认值。

## 模块与配置

- [控制启动文件](../src/onboard_control/launch/control.launch.py)默认将同工作区 `line_follow/run.sh` 的绝对路径传给 `line_follow_worker`。空值只关闭图像进程。直接起裸节点默认空值。机载需要项目 Python 环境、OpenCV、NumPy、现有校准包和本架原生构建的 `_correction_native`。相机只读取所选机型 `correction/` 下的 camera.conf、lens.conf、intrinsics.yaml 和 extrinsics.yaml。不能根据相同机型编号跨机复制标定。仿真档案不打开实机设备。
- [采集与检测](line-detection.md)由单独进程负责。通过[共享采集端](downcam-sharing.md)与 Tag 及录像共用 UVC 相机。镜头核对后才接收新帧。按各自频率选帧，巡线默认 15 Hz，采集端只在需要时解码并复用同帧灰度图。默认不叠加、不重编码、不写图。慢处理时覆盖旧输入，超过 120 ms 的新观测不生效。
- [几何与采样](line-geometry.md)使用 FCU 中心的 Odin raw 和姿态。ROS 参数 `line_ground_z_m` 是控制本地系地面高度，默认 0 m，应按场地与起始高度核对。extnav 明确未修正时使用原点偏移，修正有效时使用该 revision 的旋转和平移。建立任务映射后失去基准或 raw 连续性会中止任务。无校准结果也可工作。
- [进程管理](../src/onboard_control/src/line_worker.cpp)在后台线程以私有有界 SOCK_SEQPACKET 通信。输入为时间、任务和航段标识、raw、变换、原目标及上次采纳的几何，输出为同一代次的新观测或失败原因。图像不进控制器。控制周期仅尝试交换最新快照。未选时无子进程、无相机或定时轮询。退出、替换和接管均隔离迟到包并异步回收子进程。
- [任务坐标映射](../src/onboard_control/src/line_task_frame.cpp)只适用于当前任务的共线航段。持续、独立的直线观测可修正航段方向和横向位置。轨迹、到点、末点保持和折返使用同一映射，保留原始任务数据、里程计进度、高度、yaw 和 Tag 校准流程。执行器在到点前等待修正收敛及原有速度和悬停条件。新任务、取消和非共线换段清除映射。
- [参考修正](../src/onboard_control/src/line_reference.cpp)在映射后只补偿剩余局部误差。短期目标限 0.22 m，在到点容差外 0.85 m 内渐退，折返时按相同距离恢复。剩余误差在胶带半宽内时不追加局部修正，再经两条带宽逐渐增至全量。换基时仍保留起步渐入。总横向目标限 1.30 m，速度目标限 0.13 m/s，轨迹附加横向加速度限 0.12 m/s²，阶跃或失去历史时为 0.18 m/s²，加加速度限 0.8 m/s³。方向证据不足时启动加速度限 0.025 m/s²。沿程仅补偿方向旋转造成的投影差。
- [持续修正和误跟恢复](line-geometry.md#持续修正和误跟恢复)说明证据门限和保护条件。已建立映射后，外推不确定度过大、连续独立观测无法消歧、定位失效或超出验证范围时中止任务。正常 GUIDED 且位姿有效时转当前点悬停，保留既有飞控和通信保护。黑线不提供障碍物信息，也无法单独保证落点安全。
- [校准交接](../src/onboard_control/src/waypoint_calibration.cpp)只申请校准事务独占，巡线读图进程保留。入点后[自动寻码](tag-waypoint-workflow.md#本次航线自动寻码)仍用原段几何和相同的修正器。换向不改变坐标轴或历史，短搜不使用终点渐退。正式采样到融合期间只跟踪 raw 连续性，暂停巡线修正。按原流程复核应用、最终样本、融合和稳定。若有历史及后续航段，额外检查同一稳定窗口内悬停参考的水平位移。若超过到点速度上限乘实测窗口时长，继续跟随物理锚点并重新核实稳定。这样可以识别速度回报已接近零而 EKF 坐标还在平移的情形。同一 job 已停止并释放资源和独占权后，下一航段才恢复局部误差修正。在此之前只用已确认的 raw 映射，换基后重算剩余偏差，返程重定符号。

## 可选同流录像

在机载服务用户的 `~/recordings/line-follow.until` 写入截止时刻的 Unix 整秒即可启用。例子在翻新机本地执行，下一次巡线取得相机后生效，持续至指定时刻。需要同时部署 `line_follow/recording.py` 和 `worker.py`。

```bash
mkdir -p "$HOME/recordings"
date -d '+1 hour' +%s > "$HOME/recordings/line-follow.until"
```

每次取得相机单独建立 `~/recordings/line-<时间戳>-<进程号>/`。在回复控制器之后将同一份 JPEG 放入最多 8 帧的异步队列，按巡线实际处理节奏保存，通常约 15 Hz。没有可见线时仍可记录。没有巡线采集的阶段无视频。存储不足 5 GiB 或写入异常时停止本次录像，队列满时丢录像帧，提示写入机载日志。到期不再接收新帧，移除标志文件只影响下一次启动。意外断电可能截断末帧。

`flight.mjpeg` 为原始压缩帧串，`frames.csv` 保存系统采集时间、单调时钟、相机序号、字节偏移、帧长、发送状态及累计录像丢帧数。`sent` 只表示送入控制套接字。与遥测对齐用 `stamp_ns`，按偏移和长度读取完整帧。日常预览可用 `ffplay -f mjpeg -framerate 15 flight.mjpeg`，固定帧率预览不反映真实帧间隔。

## 验证和排查

[执行器](../src/onboard_control/src/line_execution.cpp)借用现有诊断写线程记录 `[LINE_FOLLOW]` JSON。按 task、segment、session、revision 和时间关联原有控制记录。先看 `camera`、`reason` 和 `age_s`，再对比 `residual_m`（当前变换下的线位置）、`error_m`（相对车辆的误差）与 `shift_m`（实际横向附加量）。`mapped_goal` 为本地到点目标，`task_shift_m` 为当前站位的长期横向量，`along_shift_m` 为实际纵向投影修正，`uncertainty_m` 为长期外推不确定度。保护原因见 `guard` 事件。`distance_m` 是距上次观测的位移，`travel_m` 是累计航程。队列覆盖和诊断丢弃单列。校准交接可检索 calibration_hold、applied、settling、fused 和 resume。

用 `bash tests/run.sh --group waypoints flight` 做检测、运动学、协议与执行器回归。ROS 夹具仅使用虚构端点。离线精度见[实拍评测](line-detection.md)，独占相机时的历史性能见[翻新机台架](line-bench.md)，共享性能见[开发机回放](downcam-sharing.md)。开发机隔离 SITL 的[闭环结果](../visual_simulation/line/results.md)逐场景列出航迹、交接和超界项，另见[复跑与专项回放](../visual_simulation/line/README.md)。实飞另由用户验收。
