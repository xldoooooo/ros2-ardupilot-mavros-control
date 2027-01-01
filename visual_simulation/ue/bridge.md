# UE 观察窗与状态回放

[状态发送端](bridge.py)只在 Ubuntu 的 `127.0.0.1` 监听。UE 主动连接，不接收飞控指令。下文命令从仓库根目录运行。场地名为 `fuyang` 或 `jiande`，两端要一致。使用合成演示或重算记录前先构建[植株求解器](../factory/physics.md)。

## 地面站直接观察

在[飞行页](../../docs/digital-twin-usage.md)点击「数字孪生」，无需手动运行下列回放命令。地面站的 [TwinLink](../../ground_station_core/qt_ui/twin_link.py) 以独立进程和有界本地消息传送显示值。[观察进程](../twin/__main__.py)与工作台共用 [ObserverServer](observer.py)。本机只监听随机回环端口，杭州沿用 18785。一个已交给 TCP 的包写完前，只替换下一份完整快照。

`display_packet` 沿用下文二进制格式，头部增加 `twin.v=1`，包含来源、定位段、有效性、双时钟、姿态插值依据、视角、光学外参和图层，无科研取图项。未连接、失效与停更分别标记。UE 端见 [FarmTwin](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmTwin.cpp)。开发验收时 `-TwinCheck` 写出视口时间线，`-TwinCounter` 在左上角绘制逐帧编号，日常关闭。杭州与 Ubuntu 时钟独立，不计算跨机单程延迟。

## 独立回放

在一个终端选择一条命令，等候接收端连接。默认播放 11 秒合成演示。资料包需要同名的 `.jsonl` 和 `.bin`。原资料包两组样本均为富阳，不能套用建德的器官编号。

```bash
p=.venv/bin/python
$p -m visual_simulation.factory.dynamics --build
$p -m visual_simulation.ue.bridge --scene fuyang --port 18785
$p -m visual_simulation.ue.bridge --replay "$samples/flight.jsonl" --speed 2
$p -m visual_simulation.ue.bridge --record "$record" --scene jiande
```

本机运行时，另一个终端调用已打包的 UE 可执行文件。将 `ue` 设为可执行文件的绝对路径，`data` 设为包含场地子目录的导出根目录。以下以富阳为例。

```bash
.venv/bin/python -m visual_simulation.ue.export --farm fuyang --output "$data"
"$ue" -Farm=fuyang -FarmData="$data" -StatePort=18785
```

综合仿真平台连接 HZ 只用 `--observer-only`。在 Ubuntu 状态发送端开始监听后开第二个终端。下列命令核实直连网卡、主机身份和密钥，只在 HZ 回环地址转发到 Ubuntu 的同一观察端口。HZ 只需配套独立包，无需旧基准工程或引擎 SDK。保持终端开启，在 HZ 的仿真模式中选择相同场地和布局，连接 `127.0.0.1:18785`。先关闭观察窗，再用 Ctrl+C 结束隧道。禁止转发飞控、ROS 或科研相机端口。

```bash
.venv/bin/python -m visual_simulation.ue.hz --observer-only
```

以下命令只用于旧工程独立复测。综合平台观察请跳过此段。[双机入口](hz.py)的 `--capture` 会先同步旧副本，须提前协调工程和设备使用时段。每轮使用新目录。结束后回传记录。

```bash
.venv/bin/python -m visual_simulation.ue.hz --output "$output" \
    --run "stream-$(date +%s)" --capture --tunnel 18785 -- -Farm=fuyang -StatePort=18785
```

独立发送端从首个有效样本计时，`--speed` 只调整显示节奏，依次发送全部有效状态，最后断开。终端统计的是发送量，图像交付和帧率另测。`--record` 先按[冻结航次](../replay.py)核对输入，再从驱动记录重绘。需检查完整曝光索引和物理步之间的姿态时用下面的分卷回放。

## 跨卷回放同一航次

将 `--replay` 指向 [ue.record](record.py) 导出的目录，即可按 `summary.json` 中的顺序连续播放。保留目录内的 `frames.jsonl` 和各卷同名的状态、二进制文件。下例中 `record` 指原始航次目录，`replay`、`images` 指待创建的目录。观察和科研采集分开运行。

```bash
p=.venv/bin/python
"$p" -m visual_simulation.ue.record "$record" --output "$replay"
"$p" -m visual_simulation.ue.bridge --scene fuyang --replay "$replay"
"$p" -m visual_simulation.ue.sensor --farm fuyang --replay "$replay" \
    --camera-rig "$record/camera_rig.json" --sensors all --output "$images"
```

- 回放开始前核对场地、版本、总行数、分卷范围、每卷文件及曝光索引的 SHA-256。读取时检查会话、装配、源时刻、器官表偏移和曝光对应关系。整程只建立一次连接。在线 `frame` 使用全局序号，`volume` 与 `observer_frame` 指向原卷和卷内行，`source_frame` 保留原始 FDM 序号。
- 观察窗每个状态只接收一份物理快照。科研图像按 `frames.jsonl` 中实际成功的曝光读取原 `seq`、`exposure_ns` 和 `T_world_camera`，保留原时钟和光心姿态。未订阅、丢帧及单纯的物理驱动状态不会补拍。重新开始采集会换会话，跨卷时不换。
- `--start`、`--stride`、`--count` 按全局状态行选取，含没有图像的行。V2 的 `delivery.json` 和 EGL 的 `bench.json` 在 `recorded_source` 中另列原航次全程统计，避免把离线重绘的收图数量当成原闭环结果。
- 单独传 `replay-002.jsonl` 仍可观察这一卷，卷内编号从零开始。此类观察文件未内嵌曝光请求，科研采集应传整个目录和原装配。旧单文件轨迹、单文件 V2 曝光表及原双路协议的命令保持可用。
- 同一 L1 布局允许有多版原生网格。新版分卷清单保存 `mesh_version`、`hall_hash` 与 GLB 的 `hall_sha256`。本机 UE 校验实际几何和烘焙，输出 `native.json`。EGL 按航次版本生成网格并核对 GLB。旧清单不含版本时按原航次清单的 `scene.world.crop.mesh_version` 准备 UE 数据，EGL 加 `--mesh-version` 指定该版本。
- UE 与 EGL 回放、导出和光学复核分别核对所有已声明的网格版本和场馆签名。分卷或逐行记录中任一处冲突即报错，缺少字段的旧数据仍可读。纯状态桥和外接 `--port` 模式没有远端已加载资产摘要，只能核验输入记录的一致性。

## 跟随工作台

在支持植株动力学的场地，地图工具栏提供独立观察目标。选择目标后点「UE 重绘」才开始监听。切换目标会断开旧观察窗，再次点击即可连接新目标。科研后端、控制权和采集订阅保持不变。

| 目标 | 启动条件和操作 |
| --- | --- |
| 本机观察 | 设置下列程序与数据目录，工作台为显示进程分配独立回环端口。L1 场地先核验布局修订、网格和器官表。关闭后只回收该观察进程 |
| HZ 观察 | 无需安装本机 UE。保留科研程序路径也不会启动本机显示进程。等出现「UE 等待 18785」后，在另一个终端运行上面的 `--observer-only`，再由 HZ 选择配套场地接入 |
| 外部回环 | 兼容原 `VISUAL_SIM_UE_PORT` 指定的自定义本机端口，0 表示动态分配。18785 专用于 HZ 观察，18786 为保留端口 |

```bash
# 配置本机 UE。仍可在本机科研时单选 HZ 观察。
VISUAL_SIM_UE="$ue" VISUAL_SIM_UE_DATA="$data" \
    .venv/bin/python -m visual_simulation workbench --scene visual_simulation/layouts/jiande-04.json

# 已有航次。工作台默认只打开记录。
.venv/bin/python -m visual_simulation workbench --record "$record"
```

Ubuntu 本地建议使用匹配的 Linux Shipping 包。Development 包可能自行开启引擎追踪端口，即使禁用消息插件，也应在只有回环接口的独立网络命名空间中启动。科研相机由隔离 SITL 的进程管理，勿将其端口或飞控端点转发到 HZ。

连接后按钮标明「编辑重绘」「演示重绘」「实时重绘」或「回放重绘」。核对科研原片请在工作台查看同一航次的曝光索引和 JPEG。可在时间轴上暂停、变速、倒退或跳转。UE 使用已导出的场景，编辑架排、标牌或地面后需重新导出并同步资产。再点观察按钮或关观察窗即可断开。若本机观察程序仍未退出，工作台随后只向该子进程发终止信号。外部程序只断开 TCP。

[Qt 适配器](../workbench/unreal.py)优先复用三维观察器的 [Motion](../factory/rig.py)。二维回放按同一算法求解。每次取光标时刻及之前最后一条 `drive` 的四桨相位、转速和器官表。如果两次物理步之间有更新的实录曝光，使用该曝光对应的 FDM 位姿和云台关节，保留原物理步的 `plant_source_s`。无 `drive` 的旧记录退回已有位姿流，电机状态可能是估算值。停表时不积分，倒退从检查点恢复，跳转仍计算其间所有物理步。积压时只替换尚未交给 TCP 的完整观察快照，科研相机独立按源时钟核账。

观察连接没有定时心跳。加载和暂停期间允许长期没有数据。外部 TCP 断开后，HZ 保留最后完整画面，Qt 显示「UE 待重连」并保留同一端口。恢复隧道并确认场地后，重连时发送当前完整状态。按 `run_id` 和采集 `session_id` 核对同一航次，按 `layout_id`、`layout_revision`、`layout_hash`、`mesh_version`、`hall_hash`、`binding_hash` 核对场地和物理绑定。相机与任务查 `camera_ids`、`rig_hash`、`plan_hash`，观察进度查 `source`、`source_s`、`paused` 和 `playback_speed`。旧记录可能缺项。编辑和演示产生的临时会话不作为采集证据。

## 接收格式

每包依次读取小端 `uint32` 头长度、该长度的 UTF-8 JSON、`count` 个小端 `<I4f` 记录。TCP 可能分包或合包。状态头含 `scene`，内联数据固定 `offset_bytes=0`。观察流仅发送允许的显示字段，过滤本机路径和科研相机请求。接收端先核验整帧，再清空器官表并按全局编号散写 ENU 位移三分量（米）和扭角（弧度）。零条记录表示所有器官恢复静止。

`frame` 从 0 开始计源样本，`t` 为记录秒，`plant_source_s` 为物理源秒。角度均用弧度，旋向已包含在 `phase_rad`，接收端直接使用绝对相位。坐标和曝光时刻遵循[时空契约](../contract.md)。状态流仅供渲染，算法仍只接收图像和允许的标定信息。
