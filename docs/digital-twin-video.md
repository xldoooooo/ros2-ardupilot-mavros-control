# P10 离线视频对照

[video.py](../visual_simulation/twin/video.py) 读取已结束的航次。每次选一个镜头和一段原始序号，左侧独立检测原片，右侧用曝光时刻的估计位姿绘制几何预测。默认仅使用 CPU，`--ue` 可调用本机 UE 离屏成像。两个入口均不启动 ROS、地面站或飞行链。输出仅供相对比较，不能据此判断安全净空或实机绝对定位精度。

## 使用

从仓库根目录执行，把输入和输出目录换成本机路径。输出必须是 `visual_simulation/local` 下、原始航次以外的新目录，写入前通过共享容量预检。先用默认的 8 帧确认身份与时钟。

```bash
.venv/bin/python -B -m visual_simulation.twin.video "$RUN" \
  --camera down --pose ekf --start 350 --count 6 \
  --output visual_simulation/local/video-check-down

.venv/bin/python -B -m visual_simulation.twin.video "$VIDEO_INDEX" \
  --camera gimbal_left --start 20 --count 8 \
  --output visual_simulation/local/video-check-left
```

也可用 `from visual_simulation.twin.video import analyze`，调用 `analyze(source, output, camera="down", pose="ekf", start=0, count=8)`，返回汇总字典。测试入口为 `bash tests/run.sh --tests tests/visual_simulation/test_twin_video.py`。

| 输入 | 时间和身份依据 |
| --- | --- |
| 项目录制目录 | 读取冻结的 manifest、时间线和装配。单路按 `frames.frame` 选，默认 EKF，显式 `--pose truth` 仅供仿真真值核对。多路按 `exposures.jsonl` 的相机 ID 和 `seq` 选，核对采集会话、装配、曝光计划、FDM 源帧及源时刻。支持松散 JPEG 和原片分卷，缺原片的事件索引不会借邻帧。 |
| 巡线实机 `frames.csv` | 按 `sequence` 选，先核对索引、字节区间和 `flight.mjpeg` 总长度，归档有 SHA256SUMS 时核对索引摘要。只解码指定帧，不遍历录像校验整个媒体摘要。采集 `mono_ns` 与 `stamp_ns` 只用于采集时钟诊断。缺真实曝光时仍保留原片检测，拒绝生成匹配结果。 |
| 外部 JSON | 一份索引绑定一个航次、镜头、连续定位段和配准版本。按 `seq` 选。支持原始估计位姿或 P8 地面站 JSONL 快照，保留原始时间来源。 |

打开输出的 `index.html`，拖动滑块、点击曲线定位或逐帧切换。播放按相邻曝光间隔推进。缺少连续时间时暂停，巡线旧档使用明确标注的采集时间。预览将两幅图放进同一 JPEG，不会随解码进度漂移。曲线横轴为所选帧次序，纵轴范围包含零点，缺测保持空白。回放是对已有录像的联合索引，不增录、不重采样。

## UE 离线重绘

```bash
.venv/bin/python -B -m visual_simulation.twin.video "$RUN" \
  --ue --camera down --pose ekf --start 350 --count 3 \
  --output visual_simulation/local/video-check-ue
```

`analyze(..., ue=True)` 等价。先安装对应场地、光照和程序，保留原场景 GLB。[video_ue.py](../visual_simulation/twin/video_ue.py) 通过 `installed_sensor(scene)` 核对本机资源，只给独立子进程传入安装路径。首次有效匹配才启动离屏 UE，使用现有回环科研传输，不占用地面站观察通道。请避开在线任务和其他 GPU 验收。

- 单路走 `sensor.Downcam`，限未改动的富阳或建德单廊、原生 refresh 内外参、1920 × 1200、零残余畸变。冻结装配走 `multicam.Backend`，每次只启用一个镜头，按照实际光学矩阵和输出网格重绘。V2 请求的曝光戳取查询时刻减本次首个有效查询时刻，保留整数纳秒。原始序号和全部源戳单独保留。
- 植株状态按航次 `drive` 的因果前缀恢复。缺驱动时使用静态场景并标为 `static`。不再现隐藏 Tag、额外噪声或滚动快门。无校时、无云台反馈和未保留原片的条目不会请求成像。无合适原生资源时明确报错，可去掉 `--ue` 单独检查几何。
- `ue/redraw-*.jpeg` 是回包原件。左右原图分别独立运行同一检测器，先检测再绘制。黄色标记原片检出，粉色标记 UE 检出，青色标记几何预测。重合时标记可能相互遮盖，页面可打开未叠加的 UE 原件。原录制的 `ue_*`、本次 UE 的 `redraw_request_s` 和 `redraw_done_s`、本机的 `redraw_host_*_ns` 分列保存。核对 `summary.json` 的 `redraw.verified`、`redraw.submitted`、`matched` 一致，并检查 `ue/ue.rc`、投递表和拒配项。仅使用同一进程的单调时钟计算时间差。

## 时间模型

[video_sync.py](../visual_simulation/twin/video_sync.py) 在整数纳秒域保留原戳，先减基准再做浮点运算。相机曝光和状态戳同钟时直接查询。项目仿真的 `sample_ns` 是成像时实际采样，`stamp_ns` 是可注入偏差的图像头。多镜头另保留计划 `scheduled_ns`（原接收单的 `exposure_ns`）、相对源戳和 `sample_delta_ns`。不能把计划时刻、图像送达、解码、显示时间或名义帧率当作曝光。

跨钟时只接收有共同事件依据的有序校时对。任一时钟不递增，或连续两对的偏移变化超过 `--step-ns`（默认 20 ms）即切段。段内以首对为基准，最小二乘拟合偏移和线性漂移。至少两对且仅在区间内换算，多段必须给出从 0 开始的 `clock_segment`。两点能定直线，不能独立验证误差。残差是校时对的状态域时刻减拟合值。未声明新段的曝光回拨将阻断该段后续匹配。

按状态源戳找相邻测量值，精确命中直接使用，否则位置线性插值，姿态按最短弧四元数插值。沿用 P8 的定位有效性、0.3 秒采样间隔和 2 米跳变检查。跨时钟段、EKF 通道、定位重置、无效样本或缺邻点均不插值。重复时间区间不能唯一归属时拒配。外部输入一旦越过定位断点，原 P9 配准失效，需独立核对新段。手动配准仅供观察。

## 外部视频索引

JSON 字段如下。冻结对象直接嵌入，用项目 `load_scene`、`CameraRig.snapshot` 和 P9 配准文件已有结构，不按机型名称从当前预设补标定。

| 字段 | 约定 |
| --- | --- |
| `version`、`session_id`、`camera_id` | 版本 1、原会话 ID、已启用的镜头 ID |
| `scene`、`camera_rig`、`registration` | 冻结场景和含 `rig_hash`、`resolved` 的装配。配准用 [P9 solve](../visual_simulation/twin/registration.py) 重新计算，绑定场地、机型、装配、坐标系及地图或会话。缺配准时仅看原图。 |
| `frame_id`、`map_id`、`origin_id` | `odom`、`fcu_local` 或 `map`，地图定位必须给地图 ID。已校准的 `odom` 还需给首条有效测量的原点 ID 并绑定到配准。后续重定位时原配准失效。 |
| `clocks` | 至少声明 `exposure_ns` 与 `pose_ns` 所在时钟域。记录了 `publish_ns`、`ground_receive_ns`、`decode_ns`、`ue` 时分别给域名。UE 的 `request_s` 与 `done_s` 为同机单调秒。 |
| `anchor_source`、`pairs` | 跨域提供同一事件的依据及 `[[相机域纳秒, 状态域纳秒], ...]`。不得拿收包或人工拖动的对应点充当曝光证据。 |
| `poses` | 有序测量行，含整数 `stamp_ns`、`pose=[x,y,z,roll,pitch,yaw]`，单位米和弧度，机体 FLU、FCU 中心。可保留 `publish_ns`、`ground_receive_ns`、`valid`、`segment` 和 `lane`。 |
| `pose_path`、`pose_sha256` | 与 `poses` 二选一。指向同目录树的 P8 快照 JSONL，`clocks.pose_ns` 填 `ros_status`。核对摘要、来源和装配，取去重后的原始状态样本。地面站 `received` 保持原单调秒。机型来源冲突或示意机体不能用于定量配对。 |
| `frames` | 按采集顺序给 `seq`、相对 JPEG 路径 `path`、`sha256` 和真实 `exposure_ns`。可保留原始头、接收、解码和 UE 事件。活动挂载需给同次曝光的 `gimbals={挂载ID:[roll,pitch,yaw]}`（弧度）及 `gimbal_source`（反馈为 `feedback`、`encoder` 或 `telemetry`，原生装配记录为 `rig`）。未知反馈不会代入中位或指令。 |

## 解释结果

需要比较两次独立 SITL 的检测结果时保留 `summary.json` 和 `details.jsonl`，按[任务提交事件对齐](digital-twin-parallel.md#比较两次任务的视觉检测)。旧版没有检测明细摘要的输出需要从原始记录重新生成。

- `pairs.csv` 逐帧保留源戳、相邻状态、插值权重、原始接收及 UE 时刻。未实测的飞控发布和地面接收留空。离线解码使用本次运行的单调钟。最近状态减查询时刻为 `pose_delta_ns`，只表示采样间隙，不等于链路时延。跨钟校时对另见 `anchors.csv`。
- `details.jsonl` 保留图像索引、两侧原测量、插值位姿、光学矩阵、检出与投影坐标。原始像素使用输出网格的 K 和 D，已矫正图像只用剩余畸变，不再次去畸变。云台用真实关节角和安装外参。下视 Tag 按物理印刷角点次序比较，区分完整入画、盒体遮挡和实际检出。巡检面板比较白色数字区域中心。默认几何预测未还原 UE 光照、植株和全部遮挡。
- 巡线复用生产检测器，逐帧独立检测。横移为检测线段中点相对最近预测线段延长线的平均垂距，单位像素。偏角为最长检测线段与最近预测切线的无向角差，单位度。相邻多线或交叉处需结合原图核实关联。
- 加 `--ue` 时，`result.redraw_detections` 和 `result.difference` 分别保留重绘图的独立检测和两图共有编号。CSV 的 `pair_tag_px`、`pair_panel_px` 为同编号 Tag 的同序角点和同编号面板中心的平均像素距离。`pair_lateral_px`、`pair_angle_deg` 把 UE **检出的**线段作为比较基准，方向为原片减重绘。没有共同检出时距离留空。两图都漏检也不会产生零误差。当左右都带同一种偏差时，两图很接近也可能各自偏离几何预测。
- `summary.json` 给出时钟域、身份、匹配覆盖率、拒配原因和分布。Tag 指标先取每帧配对角点的平均像素距离，再跨帧统计。时间缺口、未检出和未留存原片都不记成零误差。不同航次的数值不作逐帧横向配对。
