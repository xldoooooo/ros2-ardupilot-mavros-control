# UE 观察窗与状态回放

[状态发送端](bridge.py)只在 Ubuntu 的 `127.0.0.1` 监听。UE 主动连接，不接收飞控指令。下文命令从仓库根目录运行。场地名为 `fuyang` 或 `jiande`，两端要一致。使用合成演示或重算记录前先构建[植株求解器](../factory/physics.md)。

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

使用 HZ 的现有独立包时，在发送端开始监听后开第二个终端。下列命令核实直连网卡、主机身份和密钥，只在 HZ 回环地址转发到 Ubuntu 的同一观察端口，不运行远程工程、不写入任何副本。保持终端开启，在 HZ 的仿真模式中选择相同场地和布局，连接 `127.0.0.1:18785`。先关闭观察窗，再用 Ctrl+C 结束隧道。

```bash
.venv/bin/python -m visual_simulation.ue.hz --observer-only
```

旧工程离屏采集另用[双机入口](hz.py)的 `--capture` 模式。该命令会先同步旧副本，须提前协调工程和设备使用时段。每轮使用新目录。结束后回传记录。

```bash
.venv/bin/python -m visual_simulation.ue.hz --output "$output" \
    --run "stream-$(date +%s)" --capture --tunnel 18785 -- -Farm=fuyang -StatePort=18785
```

独立发送端从首个有效样本计时，`--speed` 只影响相邻样本发送间隔。依次发送全部有效状态，最后断开。终端统计的是发送量，图像交付和帧率另测。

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

以下两条命令按使用位置二选一。不设置这些环境变量时，工作台不加载 UE 窗口模块，不监听端口。

```bash
# 本机独立程序，点击 UE 时启动。使用实际二进制文件以便管理进程。
VISUAL_SIM_UE="$ue" VISUAL_SIM_UE_DATA="$data" \
    .venv/bin/python -m visual_simulation workbench --scene strawberry_fuyang

# 现有 HZ 包。先点 UE，等显示端口后再用上面的 --observer-only。
env -u VISUAL_SIM_UE -u VISUAL_SIM_UE_DATA VISUAL_SIM_UE_PORT=18785 \
    .venv/bin/python -m visual_simulation workbench --record "$record"
```

Ubuntu 本地建议使用匹配的 Linux Shipping 包。Development 包可能自行开启引擎追踪端口，即使禁用消息插件，也应在只有回环接口的独立网络命名空间中启动。科研相机由隔离 SITL 的进程管理，勿将其端口或飞控端点转发到 HZ。

在富阳或建德动态场景的地图工具栏点「UE」。连接后显示「UE 已连」，可调整编辑位姿、在 Qt 三维里点「演示」，或通过工作台记录的时间轴暂停、变速、倒退和跳转。二维模式也可回放记录。UE 使用已导出的场景，编辑静态模型、标牌或地面后需重新导出并同步资产。再次点「UE」或关窗断开状态流。本机启动的程序若仍未退出，工作台随后向该子进程发终止信号。外部程序只断开 TCP。

[Qt 适配器](../workbench/unreal.py)优先复用三维观察器的 [Motion](../factory/rig.py)。二维回放按同一算法求解。每次按光标选择不晚于它的最后一条 `drive`，位姿、四桨相位、转速和器官表取自同一个源样本。无 `drive` 的旧记录退回已有位姿流，电机状态可能是估算值。停表时不积分，倒退从检查点恢复，跳转仍计算其间所有物理步。网络积压时只合并尚未交给 TCP 的观察快照，不能拿它衡量科研相机是否丢帧。

观察连接没有定时心跳。加载和暂停期间允许长期没有数据。TCP 关闭后，Qt 显示「UE 待重连」并保留同一端口。确认隧道和场地后重新连接，发送端会重发当前完整状态。核对 `session_id`、`source`、`camera_ids`、`rig_hash`、`layout_hash`、`paused` 和 `playback_speed`。旧样本可能没有全部字段。切换场地前先断开观察窗，用新场地的原生数据和配套回放重开。

## 接收格式

每包依次读取小端 `uint32` 头长度、该长度的 UTF-8 JSON、`count` 个小端 `<I4f` 记录。TCP 可能分包或合包。JSON 与资料包一致，增加 `scene`，内联数据固定 `offset_bytes=0`。双路相机请求可另附 `sensor`。每帧先清空整个器官表，再按全局编号散写 ENU 位移三分量（米）和扭角（弧度）。零条记录表示所有器官恢复静止。

`frame` 从 0 开始计源样本，`t` 为记录秒，`plant_source_s` 为物理源秒。角度均用弧度，旋向已包含在 `phase_rad`，接收端直接使用绝对相位。坐标和曝光时刻遵循[时空契约](../contract.md)。状态流仅供渲染，算法仍只接收图像和允许的标定信息。
