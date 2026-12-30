# 多相机装配与曝光

在仓库根目录用 [camera_rig.py](../camera_rig.py) 校验、冻结装配或生成双方都能读取的光学样例。下列命令不启动 UE、ROS 或 SITL。示例的时隙数只表示计划曝光次数。

```bash
p=.venv/bin/python
out=$(mktemp -d visual_simulation/local/cameras-XXXXXXXX)
"$p" -m visual_simulation.camera_rig --examples "$out"
"$p" -m visual_simulation.camera_rig "$out/04/camera_rig.json" --sensors down,gimbal_right
"$p" -m visual_simulation.camera_rig 04 --save "$out/frozen.json"
"$p" -m visual_simulation.camera_rig "$out/frozen.json"
bash tests/run.sh --tests tests/visual_simulation/test_camera_rig.py
```

| 预设 | 科研镜头和来源 |
| --- | --- |
| [01](01/camera_rig.json)、[03](03/camera_rig.json) | `down` 与 `gimbal`。保留原单云台 +Y 光心 (0, 0.081, 0.016) m。03 展示部件 `gimbal` 实际在 −Y，旧科研通道单独挂 `legacy_left` |
| [04](04/camera_rig.json) | `down`、`gimbal_left`、`gimbal_right`，默认各 30 Hz。左侧挂 `gimbal2`，右侧挂 `gimbal`。两侧各有独立关节和标定 |
| [04-ue](04-ue/camera_rig.json) | 从 04 派生。仅将下视曝光从 8333.333 缩短至 2564.884 µs，用于两厂 UE 原生架灯下的黑线巡检。侧视和算法标定保持原值 |
| [04-fixed](04-fixed/camera_rig.json) | 从 04 派生。在世界坐标 (−1.5, 0, 1.4) m 加一台选配 `gate`，水平向东，随飞行器运动时保持原位 |
| `$out/04-mixed` | 将 04 下视频率设为 60 Hz，两侧各 30 Hz。通过修改单个实例生成 |

## 选择后端和更新 04

在 [inspection04](../experiments/inspection04.yaml) 维护巡检策略、校准和相机选择。[inspection04-ue](../experiments/inspection04-ue.yaml) 复用同一任务，指定 UE 装配与光照网格。标准巡检用 `--experiment inspection04 --backend egl` 或 `--experiment inspection04 --backend ue`，无需再填 `--camera-rig`。在 Qt 实验设置选择「04」后切换 EGL 和 UE，也会同时调整下视曝光和光照网格。ground_station 手动会话只取装配和成像选项。

要对照原曝光，可用 `--experiment inspection04-ue --camera-rig 04`，保留 UE 的 2 档网格。命令行明确传入的装配、导入和编辑过的自定义参数优先，切换后端时请核对每路频率、曝光和装配摘要。设置窗口和预检会显示与标准值的差异。历史回放直接核验随航次保存的完整快照。

在 Qt 导入装配或克隆带装配的航次后，实验设置里显示「固定」。即使与当前预设逐项相同，切换成像后端也会保留这份装配的曝光。重新选择内置「04」即可恢复随成像后端自动切换。

以左云台支架前移 3 mm 为例，只改 [04 原始装配](04/camera_rig.json) 中 `mount_id=gimbal2` 的 `T_parent_mount` 第一行第四列，将 `0.008` 改为 `0.011`。在新目录运行上方 `--examples`，再导入 `04`、`04-ue` 或 `04-fixed` 子目录中的 `camera_rig.json`。核对三份文件的左光心 X 均为 0.011 m、右光心仍为 0.008 m，重新预检任务。可用下列测试在临时副本上复现，不影响仓库预设。

```bash
bash tests/run.sh --tests tests/visual_simulation/test_camera_rig.py::test_one_mount_edit_propagates_to_04_variants_but_not_exchange_snapshots
```

`04-ue` 和 `04-fixed` 目录里的源文件只保存相对 04 的改动。交给 Windows 独立包、UE 编辑器或其他机器时，使用 `--examples` 或 `--save` 导出的完整文件。检查 `rig_hash` 识别相同生效装配，检查文件 SHA-256 识别同一份交换文件。

在原预设环境的 Qt 或 ground_station 导入移动后的快照，预检应显示 `gimbal2 · body ΔXYZ (3, 0, 0) mm`。位移按各自父坐标系比较。更换父节点时会显示两端名称。[schema.py](schema.py) 中的 `AIRCRAFT_RIGS` 供 ground_station 选择，`RIG_PRESETS` 在此基础上包含固定机位，供 Qt、样例生成和 Windows 打包共用。实验专用的曝光与频率变体单独导入。

## 异频对照

UE 异频实验可直接从 `04-ue` 派生，保留下视短曝光，只改变帧率并重算 `rig_hash`。在上面的目录中生成一份新文件，预检、成像和回放均用同一份装配。复跑下述对照时保留原 `rig_id`。给设备改名也会改变摘要。

```bash
"$p" - "$out/04-ue-mixed.json" <<'PY'
import sys
from visual_simulation.camera_rig import editable_rig, save_rig

rig = editable_rig("04-ue")
down = next(c for c in rig["instances"] if c["camera_id"] == "down")
down["fps"] = 60
print(save_rig(rig, sys.argv[1])["rig_hash"])
PY
```

从 `04-ue` 保留原装配名派生的摘要以 `68f590618a0a` 开头。明确指定这个文件时，搭配 `--experiment inspection04-ue --backend ue` 保持标准光照网格 2。若同时用 `inspection04`、`--backend ue` 和显式装配，预检会显示 MegaLights 关闭。只有显式指定 `video.ue_mega: 0` 才会启用全网格，见[双厂复跑](../multihall.md)。

复现 [EGL 异频对照](../platform-results.md#egl-工程相机)时，改用 `rig = editable_rig("04")`，另设 `rig["rig_id"] = "inspection-04-mixed"`，文件名用 `04-mixed.json`。同样只把下视改为 60 Hz，保留 8333.333 µs 曝光。这样生成的摘要以 `f649b2a4de64` 开头。用 `--experiment inspection04 --backend egl` 和该装配的显式路径运行。

下视取自 [refresh](refresh.yaml)，1920×1200，FCU 前 107 mm、下 15 mm，安装为机械估计。两侧型号均为 1920×1080、水平视角 70° 的合成镜头。04 按 [airframe03.py](../ue/airframe03.py) 的估算几何取两处枢轴 (0.008, ±0.031, 0.102) m。镜筒光心相对各自枢轴沿外侧再移 17 mm。平飞零位的光心为 (0.008, ±0.048, 0.102) m。关节只转动镜筒和这段 17 mm 杆臂。该估算不能当成实机测量。

## 编辑与冻结

编辑格式为 UTF-8 JSON。顶层必含 `schema_version=1`、`rig_id`、`aircraft_id` 字符串（保留前导零）和 `profiles`、`mounts`、`instances` 三个对象数组。各类 ID 独立唯一，使用英文字母、数字、下划线或非首位短横线。可选 `scene_parents` 声明运动组件 ID 数组。`world` 与 `body` 是内置父级。`all` 选择全部启用实例，显式测试子集可以传逗号分隔的 ID。旧命令 `both` 仍由原双路协议处理，不能与装配混用。

1. 编辑预设或从 `editable_rig(source)` 得到独立草稿。复制镜头必须分配新 ID。复制关节时也要给它新的 `mount_id`，共享同一挂载的镜头始终共用关节。
2. `load_rig(source)` 可读预设名、文件或字典。[校验器](schema.py) 检查父链、矩阵、原生标定、裁切范围和路径，返回带 `resolved` 和 `rig_hash` 的副本。调用 `save_rig(source, path)` 将它保存并重新读回校验。
3. UE 编辑另存时移除顶层 `resolved` 和 `rig_hash`，保留原始字段。Ubuntu 再冻结，按 ID 对照前后 `resolved` 和摘要。带旧摘要或不一致展开参数的文件会被拒绝。运行时 `CameraRig` 持有独立快照，原文件与外部副本的编辑不改变已开飞的装配。

`resolved` 为逐实例的生效配置数组，包含未启用项。传入 UE 科研模式的是冻结文件，具体协议见[状态桥](../ue/bridge.md)。`rig_hash` 是除自身外的配置 SHA-256。计算时按各自 ID 排序四个对象数组，以 15 位有效数字归一化 JSON 浮点数，整数值按整数编码，键排序并紧凑序列化。用本机校验器生成摘要。型号中的 `source` 仅注明来历，标定直接写入 JSON，运行不访问原标定目录。

## 字段与单位

矩阵按行存储，左乘列向量。`T_parent_child` 将子坐标变到父坐标。世界 ENU、机体 FLU、光学系右/下/前。长度 m，时间 s，角度 rad，字段后缀另有说明的除外。UE 边界才转换厘米和手系。

| 对象 | 字段与默认值 |
| --- | --- |
| 型号 | `profile_id`，原生整数 `width,height`。优先无斜切的 `K` 3×3（px）。没有 K 时用 `focal_length_mm` 与 `sensor_width_mm` 或 `hfov_deg` (0, 180) 推导，假定方形像素。冲突给出提示。`distortion_model=plumb_bob`，`D=[k1,k2,p1,p2,k3]` 默认全零 |
| 镜头设置 | 型号默认值可在实例同名字段覆盖。`output_mode=rectified` 或 `raw`。`reference_ev=-8.65`（refresh 为 −7.9），`exposure_us=8333.333`，`gain=1`，`white_balance_k=6500`，`focus_m=1`，`aperture=0` 关闭景深，正值为光圈数。`jpeg_quality=92` 可取 1 到 100。曝光时间不能长于一帧 |
| 挂载 | `mount_id,parent_id,T_parent_mount`。父级可为机体、世界、其他挂载或已声明的场景组件。可选静态误差 `T_install_error` 右乘基座，仅作用物理侧。两者均为 4×4 刚体变换 |
| 关节 | 不设 `joint` 时固定。设为对象时 `mode=stabilized` 反向补偿俯仰和滚转，也可选 `manual`。本地 X、Y 依次对应滚转、俯仰，关节矩阵 `Rx(r) Ry(p)`。`home_rad=[0,0]`，`limits_rad` 每轴默认 ±π/6 并包含零位。`stabilization=0.9` 可取 0 到 1。`response_s` 一阶时间常数与 `max_rate_rad_s` 每轴速率上限均默认 0，即关闭该项。04 使用 0.04 s、π rad/s |
| 实例 | `camera_id,profile_id,mount_id,T_mount_camera`。用途 `role=monitor`、`navigation` 或 `inspection`。`enabled,required` 均默认 true。禁用必需镜头时 `all` 拒绝运行，改为选配需显式取消 `required` |
| 时钟 | `fps=30` 可为非整数，`phase_ns=0` 为非负整数，`sync_group=mission` 共用时间原点，`seed=0`。曝光时钟和故障随机数按实例独立 |
| 标定 | `physical` 与 `algorithm` 按需覆盖型号的 `K,D`。给定宽高时必须等于原生尺寸。算法可单独覆盖 `T_fcu_camera`。物理位姿由挂载链解算，算法只使用名义标定。独立场地支架的零位变换以挂载根为准，不能用于 FCU 导航 |
| 输出网格 | `crop=[x,y,w,h]` 从原生像素取整矩形，默认整幅。`output_size=[宽,高]` 默认裁切尺寸。按像素中心缩放，例如 `cx'=(cx-x+0.5)×宽/w-0.5`。焦距同比缩放，裁切按比例减小有效感光宽。原始 D 不随缩放改变，校正输出和相应算法的有效 D 为零。原始 D 仍保存在 `physical` |
| 输出 | `outputs.preview,record,snapshot,stream,ros` 默认 false。`codec=h264` 或 `mjpeg`，`bitrate_bps=8000000` 用于 H.264。`path={camera_id}` 是媒体 cameras 目录下的相对目录，支持用斜杠分层，每段用字母、数字、下划线、短横线，不同通道不得重名。示例已显式启用录像等用途 |
| 扰动 | `effects.noise_std` 为 8 位通道高斯噪声标准差。`rolling_shutter_s` 为从上到下读出时长，不超过周期。`delay_s`、`jitter_s` 为交付延时与均匀抖动半宽，负总延时截为零。`drop` 为模拟丢帧概率。均默认 0 |

## 接入与复查

```python
from visual_simulation.camera_rig import CameraRig, ExposureClock

rig = CameraRig("04")
settings = rig.cameras
clock = ExposureClock(settings)
pose = [0, 0, 1.25, 0, 0, 0]
matrices = rig.poses(pose, t=0)
for slot in clock.due(0):
    print(slot, matrices[slot["camera_id"]])
```

- 每个源时刻只调一次 `poses`。可传 `commands={挂载ID: [roll,pitch]}` 和 `parents={场景ID: T_world_parent}`。指令覆盖零位设定，自动模式仍叠加补偿。返回各路 `T_world_camera`，`gimbals` 记录实际相对姿态的 ZYX 欧拉角。默认缺父级报错。批处理用 `allow_missing=True` 时需逐项处理 `unavailable`，严禁把缺失镜头当作成功。
- 闭环用 `exposed_poses(pose, source_s, drive)` 消化自上次调用以来全部 60 Hz 物理源。夹在两个源样本之间的曝光临时解算姿态，沿用上一次云台指令。停用、增开或积压图像均不改变后续关节历史。
- 回放用 `body_poses(gimbals)` 从实录关节恢复机载镜头的 `T_fcu_camera`。以挂载 ID 查找实际旋转的 ZYX 欧拉角 `[roll,pitch,yaw]`。缺少的关节取机械零位，省略整个参数时读取当前关节。此接口跳过世界和外部支架，不积分、不改写关节历史。
- 仅为启用滚动快门的镜头计算 `rates[camera_id]`，单位 rad/s。角速度取相邻物理源的光学姿态差，包含云台运动。临时曝光用本次姿态与最近驱动差分，首个样本为零。停止订阅后重新开图也沿用物理时钟。
- [曝光调度](exposure.py) 用序号乘有理周期并舍入到最近纳秒。相位在组原点之后，`ExposureClock(settings, group_origins=...)` 可指定各组整数纳秒原点。`due(now_ns, active=...)` 只返回截至该时刻新到期的订阅槽，省略 `active` 按全选计划采集。无需求时传空集合，恢复订阅不补帧。停表不重复。跳转先 `clock.seek(now_ns)` 换会话，另用 `rig.restore(checkpoint)` 恢复关节，再顺序消化源记录。
- EGL 对曝光和增益作相对响应，白平衡、薄透镜景深是近似。滚动快门以曝光中点为参考，按光学系角速度重投影，在 4 px 网格插值，不模拟逐行平移、运动物体重遮挡或多次曝光积分。读出与噪声在 JPEG 前执行，UE 原始 JPEG 链路拒绝重复处理。传输延时、抖动和丢帧由 `delivery` 按相机 ID、种子和曝光时间生成。实际积压另计。各后端是否达到实时须看对应采集记录。
- `--examples` 的 `source.jsonl/.bin` 是无器官位移的 600 帧合成光学记录。`projection.json` 含左右不同的参考标靶、地面 Tag 角点和图像内像素，`null` 表示该点在相机背后或画外。参考点仅用于数学比对，不会更改原场景几何。源帧 60、180、300、420、540 依次检查静止、滚转、俯仰、换向、仅右云台动作。两份 `schedule.jsonl` 给出 [0, 10 s) 应曝光时间和对应变换。六个错误样例及预期错误见 `invalid/` 与 `summary.json`。

## 从多廊航次导出观察回放

使用已结束的多廊 SITL 航次、相同版本的场地资产和[植株求解器](../factory/physics.md)。`record` 是航次目录，`out` 是尚不存在的输出目录。[导出器](../ue/record.py) 逐条推进物理源，独立复算云台，与曝光记录核对源时刻、光心变换、转速、桨相位和植株偏转峰值，并校验保留原片的长度与 SHA-256。发生版本或资料冲突时不会发布半成品。

```bash
.venv/bin/python -m visual_simulation.ue.record "$record" --output "$out"
.venv/bin/python -m visual_simulation.ue.bridge --scene fuyang --replay "$out/replay.jsonl"
```

在 [UE 观察窗](../ue/bridge.md) 用相同场地和布局连接状态桥，或直接加载 `-Samples=<输出目录> -FarmReplay=replay`。每卷独立可读，默认到 1 GiB 稀疏表或 12 万帧换卷。可用 `--max-bin-bytes` 限制每卷二进制字节数。按 `summary.json` 的 `volumes` 依次加载，卷内帧号从零开始，全局帧号和航次时间连续。观察记录不嵌成像请求，也不复制 JPEG。

| 文件 | 核查方式 |
| --- | --- |
| `replay.jsonl` 与 `replay.bin` | 原始 FDM 序号是 `source_frame`。`source_s` 为位姿源时刻，`plant_source_s` 为已积分的最近物理时刻，`gimbal_source_s` 为最近实录关节时刻。两次驱动之间的曝光保留真实位姿，复用同一稀疏表。每帧可独立跳转。 |
| `frames.jsonl` | 各路 `camera_id,seq` 唯一。`frame` 为原始 FDM 序号，按 `volume,observer_frame` 查对应卷内状态，或按 `global_frame` 跨卷定位。`path` 相对原航次目录。投递失败或只保留抓拍时省略路径。 |
| `summary.json` | 场地、装配和输出文件摘要，每路成功、丢失、仅抓拍、已核验原片和未订阅数。转廊 `start_t,end_t` 来自航点实测到达时间，缺少记录时为空。 |
