# UE 5.9 草莓工厂

[StrawberrySim](StrawberrySim/StrawberrySim.uproject) 从项目 GLB 和物理状态构建富阳、建德两个六层厂房。独立观察窗、云台、下视共享场景和形变，分别渲染。UE 只负责成像。Qt、EGL、OpenCV、无显示实验和机载程序都不依赖 UE。

![富阳厂房，演示第 192 帧](preview.jpg)

## 准备数据

从仓库根目录运行。Ubuntu 使用[项目仿真环境](../README.md)，C++17、OpenCV 和 NumPy。静态遮蔽另用 SciPy 与 EmbreeX。脚本构建植株求解器，分别导出两地原生和细分网格、贴图、静态遮蔽及两份隔离实验计划。开发时请使用独立的输出目录。

```bash
p=.venv/bin/python
data="$PWD/visual_simulation/local/ue-farm"
out="$PWD/visual_simulation/local/ue-runs"
samples="$PWD/agent/codex/task8-hz-de258a5/Task8/samples"
bash visual_simulation/ue/prepare.sh "$data"
```

仅需原生网格时可直接运行 `$p -m visual_simulation.ue.export --farm fuyang --output "$data"`，省略烘焙及细分开关。项目未携带 UE 引擎、实拍媒体或第三方素材包。只读样本目录包含 `demo` 和 `flight` 各一对 JSONL、BIN，均为富阳。没有资料包时可用[实时状态流](bridge.md)从求解器生成两地演示。

## HZ 编译、回放和回传

HZ 使用 F 盘 UE 5.9、MSVC 14.50.35737 与 Windows SDK 10.0.26100。只读资料位于 `F:\UE\Task8`，工程在 `F:\UE\Projects\StrawberrySim`，结果在 `F:\UE\Benchmarks\Task8`。每轮使用不同的名称。

```bash
run_farm_hz() { "$p" -m visual_simulation.ue.hz --output "$out" "$@"; }
id=$(date +%Y%m%d-%H%M%S)
run_farm_hz --data "$data" --run "build-$id" --build
run_farm_hz --run "hover-$id" --capture -- -FarmReplay=demo -StartFrame=192 -RunFrames=1 \
   -Detail -Baked -Temporal -AisleShadows -SaveEvery=1 -Warmup=80
run_farm_hz --run "flight-$id" --capture -- -FarmReplay=flight -Detail -Baked -Temporal -AisleShadows
run_farm_hz --run "jiande-$id" --capture -- -Farm=jiande -View=aisle -Detail -Baked -Temporal \
   -RunFrames=1 -SaveEvery=1
```

[hz.py](hz.py) 每次核对路由 enp5s0、10.10.10.1 → 10.10.10.2、固定主机密钥、主机名和 F 盘文件。任何预检失败即停止远端写入。它按 SHA-256 比较白名单路径，保留远端独有文件，冲突时先手动合并。上次共同哈希在 `StrawberrySim/Saved`。不传 Saved、DDC、Intermediate、Binaries 或现场图库。改过 [Shader](StrawberrySim/Plugins/Strawberry/Shaders) 后用 `run_farm_hz --run "mat-$id" --materials` 在编辑器中重建两个可编辑材质并校验回传。已经保存的材质可直接编译和打包。

[run.ps1](StrawberrySim/Source/run.ps1) 渲染前增量编译 Editor，用真实 DX12 离屏执行。每轮会取回参数、退出码、构建及渲染日志、帧时、原图。连接中断后可用 `run_farm_hz --get --run "hover-$id"` 补取已完成轮次。核对 `render.rc`、`LogFarm`、实际适配器、图像内容和帧数。无截图时测吞吐，逐帧 PNG 的耗时含压缩写盘。

### 机位和画质

| 开关 | 效果 |
| --- | --- |
| `-View=aisle / canopy / drone` | 与 Qt 通道、果叶、机体的固定机位对比。分别选择一个值，静态图不传回放参数 |
| `-View=berries / follow` | 微距或跟随。默认跟随。观察窗的景深、曝光与科研相机独立 |
| `-Slice` | 只加载中心在 x=4～10 m 的植株块，跨区的刚性架体保留 |
| `-Detail -Baked -Temporal -AisleShadows` | 展示档细分果皮与萼片，读取[烘焙遮蔽](bake.md)，主画面 TSR，整条通道近场动态投影。科研关窗模式拒绝细分几何 |
| `-Lumen / -RackNanite / -NoLeafShadows` | 分别对照 Lumen、编辑器中刚性结构 Nanite、关闭动态叶影。程序网格的距离场和反射有局限 |
| `-StartFrame=192 -RunFrames=1 -SaveEvery=1` | 选择起点、源状态数、保存步长。默认读取到末尾，不存图片 |
| `-Sequence=0+192+660` | 指定源帧，可前后跳转。时间不连续时清空镜头历史。重复帧号的静帧名称相同 |
| `-Paced -Stride=2` | 按记录时间曝光，60 Hz 状态每两条取一张。离线样本已计算全部物理步，实时接口独立消费每条 drive |

生成无声演示视频需要 FFmpeg。先在完整 661 帧上启用 `-SaveEvery=1`，单独存档。保留 PNG 和帧时 CSV。

```bash
run_farm_hz --run "movie-$id" --capture -- -FarmReplay=demo -Detail -Baked -Temporal -AisleShadows -SaveEvery=1
ffmpeg -framerate 60 -start_number 0 -i "$out/movie-$id/main_%06d.png" \
  -c:v libx264 -preset fast -crf 15 -pix_fmt yuv420p -movflags +faststart -an "$out/movie-$id/demo.mp4"
```

## 双路、工作台和 Linux

`-Sensors=down` 生成 1920×1200 下视，`-Sensors=gimbal` 生成 1920×1080 云台，`-Sensors=both` 同时请求。加 `-Research` 关闭主视角的世界渲染。相机默认无时域抗锯齿，传 `-SensorTemporal` 比较时域重建。关窗时 `-Temporal` 同样作用于相机。三视角并发时单独的 `-Temporal` 只切换主视角。原生和重建均使用 100% 渲染比例。

```bash
run_farm_hz --run "dual-$id" --capture -- -FarmReplay=demo -Sensors=both -Research -Warmup=100 -Paced
run_farm_hz --run "three-$id" --capture -- -FarmReplay=demo -Sensors=both -Warmup=100
$p -m visual_simulation.ue.bench "$out/dual-$id" "$out/three-$id" --output "$out/rates-$id.json"

seq=1513+2623+4235+6918+6919+6920+6921+6922+6923+6924+6925+7973+11365
for profile in native temporal; do
    extra=()
    if [ "$profile" = temporal ]; then extra+=(-SensorTemporal); fi
    run_farm_hz --run "$profile-$id" --capture -- -FarmReplay=flight -Sensors=both -Research \
        -SaveEvery=1 -Sequence="$seq" "${extra[@]}"
done
$p -m visual_simulation.ue.optics "$samples/flight.jsonl" "$out/native-$id" \
    --reconstructed "$out/temporal-$id" --output "$out/errors-$id.json"
```

[bench.py](bench.py) 分开测量状态提交、GPU 读回、排队编码和写盘或发包。未保存的离线曝光在 JPEG 压缩结束时计为完成，磁盘或网络交付单测。首帧预热后开始计时。统计按实际完成时间排列，帧号用于核对缺失与重复。丢帧、乱序、到达间隔、源时间倍率都需结合原始 CSV 解读。详见[相机核验](optics.md)、[坐标契约](../contract.md)、[Qt 暂停、倒放和跳转](bridge.md)。

### 独立打包

```bash
run_farm_hz --run "windows-$id" --package Win64
run_farm_hz --run "win-replay-$id" --game "windows-$id" -- -FarmReplay=demo -Detail -Baked -Temporal -AisleShadows
run_farm_hz --run "linux-$id" --package Linux
```

两种架构可独立打包。第二条命令复测第一条已归档的 Win64 版本，后续源码改动须重新打包才能生效。HZ 使用 UAT BuildCookRun，输出到 `F:\UE\Benchmarks\Task8\dist\轮次名` 并将对应架构的 tar 和日志取回。Windows 进入该轮次的 `Windows` 子目录运行 `Show.cmd`。可将两地数据目录 `data` 和只读样本目录 `samples` 放在启动脚本旁边。缺少本地副本时脚本读取 HZ 上述 F 盘路径。仅内部使用，游戏运行库和只读样本不提交 Git。

Linux 打包需要 Launcher 中 UE 5.9 的 Linux 目标平台和匹配的 v26 SDK。仅有 clang 不能完成编译。先确认 `Engine\Binaries\Linux\UnrealGame.target` 存在。Ubuntu 取回后将 Linux.tar 解到新目录，选择实际的 Linux 游戏二进制，必要时补执行位。

```bash
dest="$out/linux-$id/stage"
mkdir "$dest"
tar -xf "$out/linux-$id/Linux.tar" -C "$dest"
export VISUAL_SIM_UE="$dest/Linux/StrawberrySim/Binaries/Linux/StrawberrySim"
export VISUAL_SIM_UE_DATA="$data"
chmod +x "$VISUAL_SIM_UE"
$p -m visual_simulation.ue.sensor --replay "$samples/demo.jsonl" --stride 2 --output "$out/loop30-$id"
$p -m visual_simulation.ue.sensor --replay "$samples/demo.jsonl" --output "$out/loop60-$id"
```

如需单测直连图像回传，在上面的 sensor 命令加 `--port 18786`，再开一个终端通过 HZ 的 `--capture --tunnel 18786 -- -StatePort=18786 -Sensors=both -Research` 连接。该模式只回放文件。隔离 SITL 不沿用这条隧道，始终在私有回环启动本机 Vulkan 进程。下视和云台按各自曝光时刻发包并保留原始 JPEG。图像效果、隐藏 Tag、偏离 refresh 的相机标定、改过的厂房或地面层会明确报错。

按[闭环准备](../README.md)构建本地仿真栈，用 sensor 的 `--sensors down`、`--sensors gimbal` 分别验证单路和双路，随后按 30、60 的顺序执行无窗口十点验收。逐轮核查实际帧数、控制周期、实时倍率、十张抓拍、录像时间线、丢帧和碰撞结果。原任务 7 的五球导轨告警仍在，不能放宽判据。运行 UE 失败时不自动替换为其他后端。

```bash
for hz in 30 60; do
    env -u DISPLAY -u WAYLAND_DISPLAY "$p" -m visual_simulation.profile_run "$out/profile-$hz-$id.jsonl" \
        batch "$data/dual-$hz.yaml" --output "$out/sitl-$hz-$id"
done
bash tests/run.sh --tests tests/visual_simulation
```

## 改动位置

- [export.py](export.py) 读取原始模型、印刷层和器官表。[surface.py](surface.py) 生成颜色和线性高度、粗糙度、透光图集。[detail.py](detail.py) 细分展示用果实，保留 UV 缝、关节和扭转臂。
- [C++ 运行插件](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private) 的 FarmGeometry 构建场景和照明，FarmState 处理坐标、时序和运动，FarmOptics 独立投影、读回和异步编码，FarmMode 驱动回放。[材质脚本](StrawberrySim/Content/Python/farm_material.py) 连接着色器与材质参数。
- [bridge.py](bridge.py) 和 [Qt 适配器](../workbench/unreal.py) 仅传状态。[sensor.py](sensor.py) 管理本机图像回传。SITL 使用显式 `video.backend: ue`，旧计划的默认后端不变。

## 结果边界

2026-12-25，HZ，UE 5.9.0，Win64 Development，RX 9070 XT。下表用 11 秒、661 个源状态的演示，预热后不存截图。主画质档和三视角的主画面都为 1080p。三视角使用原始几何、动态灯影和主画面 TSR。双路为原生像素，30 Hz 从源序列间隔曝光，首尾均计入。

| 模式 | 源状态/秒 | 帧时 P50 / P95 / P99 / 最大 ms | 下视 / 云台 |
| --- | ---: | --- | --- |
| 主视角细分展示 | 130.64 | 7.67 / 8.29 / 8.71 / 9.19 | 未启用 |
| 三视角全速 | 71.07 | 14.02 / 15.93 / 16.51 / 16.93 | 661 / 661 |
| 三视角定速 60 | 59.93 | 14.86 / 28.61 / 30.32 / 31.76 | 661 / 661 |
| 双路定速 30 | 30.00 | 33.34 / 33.62 / 33.81 / 34.07 | 331 / 331 |
| 双路定速 60 | 60.00 | 16.67 / 17.14 / 17.64 / 21.43 | 661 / 661 |
| 十点双路全速，13,090 状态 | 144.23 | 6.83 / 8.62 / 9.73 / 20.04 | 13090 / 13090 |

最终版上述离线曝光无缺帧，十点长测下视有一次 JPEG 完成次序颠倒。早期独立版三视角曾因队列拥堵丢 9 张，改为离线每步预留整组镜头位置，等待也计入用时。实测定速三视角为 59.93 Hz，峰值间隔跨过一个 60 Hz 周期。13 个完整入镜的 Tag 在原生和时域重建中都检出，角点中位误差为 0.40 / 1.01 px，单标记 PnP 的位置误差中位数为 60.13 / 29.33 mm，最大值为 120.20 / 181.35 mm。勿按这批选帧推断生产表现。

直连状态模式下，建德由 Ubuntu 单独求解 661 帧，HZ 在 11.00 秒收齐，第 192 帧受扰 1,236 个。另测独立版逐张同步往返 JPEG，30 Hz 每路 331 张全部送达，60 Hz 每路收齐 661 张但仅约 31.64 张/秒，积压约 9.94 秒。跨机观察优先使用状态流。

Ubuntu 使用 RTX 3080，Linux 目标平台未补齐，尚未完成 UE Vulkan 与 ROS 2、SITL、视觉、录像并发验收。Windows 独立跑分、SSH 回包及原 EGL 结果仅适用于各自环境。原五球导轨最小净空 −75.024 mm 与 OpenCV 目标遮挡等未通过项见[前一轮实测](../realism.md)。
