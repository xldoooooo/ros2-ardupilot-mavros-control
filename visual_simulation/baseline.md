# 巡检整合前的隔离基线

2026-12-25 在开发机测量。轻量直线和视觉闭环均使用本地 ArduCopter SITL。每个下视案例从独立命名空间、空滑窗和无修正状态开始。以下数值只描述本次合成实验。

## 复跑

按[依赖与构建说明](README.md)准备开发机。从仓库根目录执行。下视闭环无需显示服务。原轻量脚本单独使用 Xvfb。输出目录要为空。

```bash
bash visual_simulation/build_sitl.sh 4e4382e
bash visual_simulation/validate_original.sh 4e4382e
v=visual_simulation
d="$v/local/integration-baseline"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch \
    "$v/experiments/integration-baseline.yaml" --output "$d"
.venv/bin/python -m visual_simulation truth-study --record "$d/standard" --output "$d/standard/study.json"
```

以上固定了被测栈。验证当前提交时去掉两个构建命令的版本号。本轮还用 `git archive 4e4382e visual_simulation` 固定了视觉平台，显式传入 `VISUAL_SIM_STACK` 与 `ARDUPILOT_ROOT`，避免并行开发或本地未提交的生产改动混入。表中前五例和后三例分两批运行，已核对[合并计划](experiments/integration-baseline.yaml)与两批实际输入、顺序和判据相同。

## 输入与边界

- 开发机使用 Ubuntu 24.04.4、i5-12600KF（16 线程）、32 GB、RTX 3080 10 GB、驱动 580.178.04。Python 3.12.3、PySide6 / Qt 6.11.1、系统 OpenCV 4.6.0、NumPy 1.26.4、ROS 2 Jazzy、MAVROS 2.14.0、pymavlink 2.4.49、MAVProxy 1.8.74。OpenCV 视觉闭环使用 CPU。
- 原隔离栈 `05f04e1` 缺少新版控制服务和 Tag 协议字段。用 `4e4382e` 重建，核对进程加载的接口、控制器、检测扩展和 extnav 路径。ArduCopter V4.8.0-dev `5390960a`，下视机型 `+`。SHA-256 前 16 位依次为飞控 `a4a0c78e00667d51`、控制器 `0efe8de796839ff2`、修正扩展 `3fcb0244a29fd23d`、桥 `5e8257f51e2cf49e`、仿真 control.yaml `d29047400644a92a`。
- 两条链路隔离网络、IPC、挂载与 PID，仅回环，ROS 231 / LOCALHOST。轻量保留自身 GPS 与演示逻辑，飞行请求前由[独立检查](sitl/legacy_gate.py)核实 5760 两端为 SITL 与本轮 MAVProxy，5762 为同一 SITL 与 MAVROS。下视 5760 对端换为遥测进程，读回 GPS 关闭、EKF3 外部定位、`GUID_OPTIONS=8`、`simulation_calibration=false`。
- 下视种子 42，使用 [refresh](cameras/refresh.yaml) 镜头 `ba5433eb2a3e861c`，1920×1200，前 107 mm、下 15 mm。标准场景与 tag13 的服务表摘要为 `e2e0da3300b46cd4` 与 `5344016c65301a35`。标准单码、多码及其频率对照沿用[历史验收](validation.md)的原始畸变镜头和 Y +0.20 m。其余三例保留现有去畸变计划。13.22 m 注入 Y +0.12 m，随距离每米再加 6 mm。

## 实测

轻量直线按预期完成起飞、3 m 航点、末点保持和降落，得到 210 条状态和一次抓拍事件。无图像链，交付与丢帧不适用。未另设轻量随机种子。用本机 MAVProxy 日志中系统 1、组件 1 的 5 个 TIMESYNC 样本估算，飞控 40.011 秒对应单调墙钟 40.014 秒，约 0.99992 倍。

下表的成功案例均确认末点完成和落地解除武装。保护案例均应中止，观察到机载 LAND、落地解除武装和相机释放，未采纳样本或应用修正，不计为巡检成功。

| 案例 | 预期与实测 | 匹配 / 融合 / 释放 | 末点真实 XY 误差 mm | 实时倍率 |
| --- | --- | ---: | ---: | ---: |
| standard | 通过，5 点首码修正 | 1 / 1 / 1 | 11.69 | 0.99996 |
| multi | 通过，5 点逐码修正 | 5 / 5 / 5 | 17.79 | 0.99990 |
| three-tags | 通过，13.22 m 逐码修正 | 3 / 3 / 3 | 41.78 | 0.99985 |
| occluded | 预期保护，4 s 未识别 Tag 0 | 0 / 0 / 1 | — | 0.99988 |
| timeout | 预期保护，相机未收到图像 | 0 / 0 / 1 | — | 0.99997 |
| standard-15 | 通过，5 点首码修正 | 1 / 1 / 1 | 12.18 | 0.99992 |
| standard-30 | 任务通过，帧率未达标 | 1 / 1 / 1 | 15.14 | 0.99990 |
| standard-60 | 任务通过，帧率未达标 | 1 / 1 / 1 | 15.67 | 0.99992 |

末点误差取任务完成前的真值，沿用原评价器。standard 与 multi 的 extnav 水平 RMS 为 123.27、108.57 mm，EKF 为 122.11、106.52 mm，首校准悬停峰值分别 28.32、27.68 mm。multi 依次提交 [0]、[0,1]、[0,1,2]、[1]、[1,0]，与历史一致。原标准单码、多码末点分别为 11.79、18.07 mm。每档仅一次，本次差异不能说明精度提升。

| 案例 | 交付 / 丢帧 | 有订阅 / 处理 / 采纳 | 有效 Hz | 渲染 ms | 曝光至交付 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| standard | 577 / 0 | 35 / 24 / 24 | 10.00 | 19.2 / 27.1 / 74.4 | 21.4 / 29.5 / 76.7 |
| multi | 739 / 0 | 175 / 120 / 120 | 10.00 | 20.8 / 28.1 / 79.4 | 24.0 / 32.9 / 78.1 |
| three-tags | 605 / 35 | 142 / 102 / 72 | 9.45 | 31.4 / 119.7 / 218.0 | 44.1 / 338.2 / 674.2 |
| occluded | 319 / 0 | 41 / 30 / 0 | 10.00 | 28.1 / 37.7 / 90.1 | 31.5 / 45.3 / 90.0 |
| timeout | 0 / 389 | 0 / 0 / 0 | — | — | — |
| standard-15 | 867 / 1 | 52 / 24 / 24 | 15.00 | 20.6 / 30.3 / 94.5 | 23.6 / 33.5 / 95.9 |
| standard-30 | 1677 / 69 | 100 / 24 / 24 | 28.84 | 23.5 / 37.1 / 79.4 | 28.2 / 73.4 / 108.4 |
| standard-60 | 1583 / 1862 | 76 / 24 / 24 | 27.59 | 29.4 / 47.1 / 110.1 | 63.8 / 108.6 / 153.0 |

耗时按中位数 / P95 / 最大值排列。交付指相机链完成帧，按首末曝光换算频率。ROS 有读者时才发布，实际处理和采纳由校准端另记。three-tags 与轻量重建部分重叠，35 帧因渲染忙丢弃。timeout 的 389 帧全部按计划丢弃。15、30、60 Hz 各档因渲染忙分别丢 0、67、1860 帧，结束时未交付 1、2、2 帧。主机还可能同时运行集成和渲染试验。无窗口、单路 OpenCV 的 10–15 Hz 可作为首轮档位。尚未证明双相机或持续 30 / 60 Hz。

八次均为 833 µs 一步，每三步采一次，源间隔 2.499 ms，接收间隔 P95 为 5.76–6.27 ms。FDM 无序号缺口，模拟 Odin 400.10–400.13 Hz。航点跟踪参考 99.31–100.00 Hz。真值首末仿真秒除以单调墙钟跨度得表中倍率，主机接收戳按 0.2 s 一组的 Unix 与单调时钟配对插值。单独的 `truth-study` 沿用原平台拟合时轴。八份 BIN 中 16,271 条 VISP 全部配对且 Ign=0。

本机记录位于 `agent/codex/sim6/baseline/`。查 `version.log`、`loaded.log`、`gate.json`、`straight.json`、`light-speed.json` 与 `summary.json`。原始轻量工作区见 `light.log` 首行。下视记录在 `runs/` 与 `matrix/`，每例保留 `manifest.json`、`controller.json`、`timeline.jsonl`、`metrics.json`、`study.json`、帧和 BIN。新检出可用上面的命令重新生成飞行记录。
