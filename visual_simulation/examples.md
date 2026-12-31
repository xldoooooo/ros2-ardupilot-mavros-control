# 飞到第三个 Tag 与实飞轨迹回放

在仓库根目录使用[工作台](workbench/README.md)或下面的命令。**镜头去畸变**控制交给算法的画面，**Tag 校准**控制飞行中是否用标签修正定位。二者可独立开关。以下四组都使用同一去畸变镜头。

## 起飞、单程三航点、降落

[场景 tag13](scenes/tag13.yaml)只用公开几何和生成的标签图案。Tag 0、1、2 中心分别位于 X 为 0、5.06、13.22 m 的位置，航高 0.90 m，航向沿 +X。工作台在「场景 → 13.22 米 · 飞到第三个 Tag」载入一组，点击「启动实验」运行。只启动本机隔离 SITL。

[四组计划](experiments/tag13.yaml)共用翻新机镜头、10 Hz 虚拟相机和种子 42。[任务入口](sitl/mission.py)选择直线、梯形速度参考及轨迹 PD+DOB。每次在记录的 `config/control.yaml` 留存[项目参数](../config/aircraft/simulation/control.yaml)。水平参考速度上限 1.0 m/s，加速 0.35 m/s²、减速 0.40 m/s²，垂向分别为 0.20 m/s、0.15 m/s² 和 0.18 m/s²。实际运动可短时超过参考值。

先按[构建说明](README.md)准备本机 SITL。以下命令在新目录运行四组，再生成对照表和图表。已有同名记录时换一个输出目录，或对未完成的整批计划按平台说明续跑。

```bash
v=visual_simulation
d=$v/local/examples/tag13
.venv/bin/python -m visual_simulation batch "$v/experiments/tag13.yaml" --output "$d"
.venv/bin/python -m visual_simulation compare \
    "$d/no-calibration" "$d/first-tag" "$d/three-tags" "$d/ideal-odometry" --output "$d/summary"
.venv/bin/python -m visual_simulation workbench --record "$d/three-tags"
```

前三组统一给 Odin 注入 Y 初偏 +0.12 m 和每米 +0.006 m 漂移。末组不注入。下表为一次本机记录，单位 cm，距离以仿真机体中心到 Tag 2 中心的水平距离计。

| 记录 | 定位校准 | 到点 | 航点任务结束 |
| --- | --- | ---: | ---: |
| `no-calibration` | 关闭 | 20.22 | 20.21 |
| `first-tag` | 仅 Tag 0 | 9.32 | 9.30 |
| `three-tags` | 首码建立窗口，Tag 1、2 继续 | 5.63 | 2.42 |
| `ideal-odometry` | 关闭，且无注入误差 | 5.00 | 4.98 |

`summary/comparison.csv` 的 `approach_xy_m` 取进入末点校准前最后一条非校准参考的对应真值。无末点校准时取航段末尾。`endpoint_xy_m` 取航点任务完成时刻，早于降落。两次取样之间可能有额外悬停及控制响应，差值不能单独归因于最后一次校准。结果只用于检查实验和读数方法，不能作为实飞精度承诺。

## 从本机飞控日志生成轨迹和画面

选择已停止写入的本机 ArduPilot DataFlash BIN。首次使用或更新索引器后运行[构建命令](flight_log/README.md)。`--intervals` 快速列出 ARM 航次和 EV 空中片段，`--list` 计算历史航次的轨迹摘要。两者都不生成画面。可将 `tag13` 换成已重建的[现场底图 field](field/README.md)。

```bash
log=/path/to/00000045.BIN
d=visual_simulation/local/examples/flight45
.venv/bin/python -m visual_simulation.flight_log.build
.venv/bin/python -m visual_simulation from-log "$log" --intervals
.venv/bin/python -m visual_simulation from-log "$log" --list
.venv/bin/python -m visual_simulation from-log "$log" --all --scene tag13 --output "$d"
.venv/bin/python -m visual_simulation workbench --record "$d/flight-01"

# 只回放第一个有离地标记的片段，即使日志开头没有 ARM
.venv/bin/python -m visual_simulation from-log "$log" --segment 1 --scene tag13 --output "$d/ev-01"
```

- [导入器](flight.py)保留 `--flight 1`、`--all` 和科研复算 `file.BIN#1` 的 ARM 编号。`--segment` 独立按 EV 28 离地顺序从 1 编号，以 EV 18 标记落地。缺 ARM 起点、未记录离地或未闭合会在目录中注明。
- 每段使用 `XKF4.PI` 指定的 `XKF1.C`，写入独立目录，附 `track.csv`、时间线、虚拟下视帧及复现命令。`VISP` 可用时单独保留，忽略标志会中断有效轨迹。
- 沿用 EKF 局部原点，按 NED/FRD 转 ENU/FLU。先确认场景与记录的原点、轴向和地面高度适配。导入器不会自动平移、旋转或缩放到航线。回放按日志位姿生成虚拟画面，实拍录像请走「打开实拍录像」。
- 记录按原采样时间保存主 EKF 位姿和速度。画面取到期后首个有效位姿，不补造曝光或 Odin raw。光心低于地面时保留轨迹并注明缺帧。实飞估计没有独立真值，不参与仿真误差评分，也不执行校准或重新控制。
- 「回放 → 本机示例」列出 `local/examples/tag13/<组名>` 和 `local/examples/<日志名>/flight-XX` 中已有的记录。`local/` 里的现场纹理、原始资料与生成记录仅保存在本机。

## 调整镜头

在「实验设置 → 镜头输出」修改，或给 `run`、`from-log` 传下列参数。YAML 中对应 `video.rectify` 和 `video.residual_px`。详见[投影与视场](geometry.md)。

```bash
.venv/bin/python -m visual_simulation run --scene tag13 --residual-px 0
.venv/bin/python -m visual_simulation run --scene tag13 --rectify --residual-px 0.25
.venv/bin/python -m visual_simulation run --scene tag13 --no-rectify
```

以上三条是几何样例。闭环可在 `run` 上加 `--mode sitl --experiment multi`。需要四组统一镜头时复制计划，修改 `&drifting` 下的 `video` 以及 `ideal-odometry` 的 `experiment.video`。
