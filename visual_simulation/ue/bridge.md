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

使用 HZ 时，先完成指定网线直连预检、工程构建和资产同步，另一个终端改用[双机入口](hz.py)。它通过 SSH 反向转发同一回环端口，保留主机密钥和身份检查。每轮使用新目录。该模式在 HZ 离屏渲染，结束后回传记录。

```bash
.venv/bin/python -m visual_simulation.ue.hz --output "$output" \
    --run "stream-$(date +%s)" --capture --tunnel 18785 -- -Farm=fuyang -StatePort=18785
```

独立发送端从首个有效样本计时，`--speed` 只影响相邻样本发送间隔。依次发送全部有效状态，最后断开。终端统计的是发送量，图像交付和帧率另测。

## 跟随工作台

以下两条命令按使用位置二选一。不设置这些环境变量时，工作台不加载 UE 窗口模块，不监听端口。

```bash
# 本机独立程序，点击 UE 时启动。使用实际二进制文件以便管理进程。
VISUAL_SIM_UE="$ue" VISUAL_SIM_UE_DATA="$data" \
    .venv/bin/python -m visual_simulation workbench --scene strawberry_fuyang

# HZ 或手动启动的接收端。先点 UE，等显示端口后再用上面的双机入口。
VISUAL_SIM_UE_PORT=18785 \
    .venv/bin/python -m visual_simulation workbench --record "$record"
```

在富阳或建德动态场景的地图工具栏点「UE」。连接后显示「UE 已连」，可调整编辑位姿、在 Qt 三维里点「演示」，或通过工作台记录的时间轴暂停、变速、倒退和跳转。二维模式也可回放记录。UE 使用已导出的场景，编辑静态模型、标牌或地面后需重新导出并同步资产。再次点「UE」或关窗断开状态流。本机启动的程序若仍未退出，工作台随后向该子进程发终止信号。外部程序只断开 TCP。

[Qt 适配器](../workbench/unreal.py)优先复用三维观察器的 [Motion](../factory/rig.py)。二维回放按同一算法求解。每次按光标选择不晚于它的最后一条 `drive`，位姿、四桨相位、转速和器官表取自同一个源样本。无 `drive` 的旧记录退回已有位姿流，电机状态可能是估算值。停表时不积分，倒退从检查点恢复，跳转仍计算其间所有物理步。网络积压时只合并尚未交给 TCP 的观察快照，不能拿它衡量科研相机是否丢帧。

## 接收格式

每包依次读取小端 `uint32` 头长度、该长度的 UTF-8 JSON、`count` 个小端 `<I4f` 记录。TCP 可能分包或合包。JSON 与资料包一致，增加 `scene`，内联数据固定 `offset_bytes=0`。双路相机请求可另附 `sensor`。每帧先清空整个器官表，再按全局编号散写 ENU 位移三分量（米）和扭角（弧度）。零条记录表示所有器官恢复静止。

`frame` 从 0 开始计源样本，`t` 为记录秒，`plant_source_s` 为物理源秒。角度均用弧度，旋向已包含在 `phase_rad`，接收端直接使用绝对相位。坐标和曝光时刻遵循[时空契约](../contract.md)。状态流仅供渲染，算法仍只接收图像和允许的标定信息。
