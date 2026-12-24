# 共享下视仿真

## 后台复跑

按[本地构建](README.md)准备 ROS、SITL 和原生包。录像和逐包核验需要[已有依赖](../requirements-gui.txt)中的 PyAV。关闭显示服务不影响这里的 OpenCV 下视。仓库根目录运行以下命令，批次目录首次使用时须不存在。

```bash
bash visual_simulation/build_sitl.sh
d=visual_simulation/local/shared
.venv/bin/python -m visual_simulation.shared plan > "$d.yaml"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$d.yaml" --output "$d"
.venv/bin/python -m visual_simulation.shared verify "$d"
.venv/bin/python -m visual_simulation.search.score "$d" --output "$d/search.csv"
.venv/bin/python -m visual_simulation.line.replay "$d/reacquire"
```

- [计划](shared.py)复用[寻码试验](search/README.md)的场景、扰动和判据。默认跑断线重获、欠飞、无偏、过飞和搜索中图像中断。可用 `plan --only wrong occluded outside lost missed cancel odin` 单独生成故障组。改计划需换批次目录。
- 同一计划用 `batch ... --output "$d" --resume` 续跑。核验和寻码、巡线比较均按 `batch.json` 中的 `record` 取本次记录，续跑后单例回放用实际目录名。飞行预期与实际终态见 `batch.json`。共享核验可接收多个记录目录，退出码只表示帧关联和成品包核验结果。还需检查 `recording_errors` 和飞行终态。
- 用户计划可单独设置 `experiment.shared_camera: true`。默认只保活，增加 `shared_recording: true` 才录制。两项均默认关闭，沿用[已核验的 ROS 图像路径](baseline.md)。

## 边界与证据

[Feed](sitl/feed.py) 是唯一曝光源。它在图像交付点把同一 MJPEG 和帧号送入 [SharedCamera](sitl/shared.py)。它只调用生产 Source 的 offer 与 serve，用会话专属的非设备地址连接。配置必须是生成的仿真档案。连接失败不会启动采集进程，不打开 UVC。预检、[正式采样](sitl/calibration.py)和[巡线](line/ros_input.py)读取生产共享服务派生的只读灰度，慢读者只取最新帧。正式采样切换的是图像输入。未改动生产检测、融合或飞控。

生产下视保活与 Recorder 只接收私有域的 `/mavros/extended_state`。录像目录为本次记录的 `downcam/flight-*`，自动清理关闭，未启动媒体服务器或外部网关。记录器不可用时保留其余读者，检查 `downcam`、`downcam_error` 事件与 `flight.json`。录像按空中状态启停，地面帧和读者跳过的帧可无录像。生产源码路径和 SHA-256 见 `manifest.json` 的 `shared_sources`。

`timeline.jsonl` 中的 `frames` 保存曝光系统时刻 `sample_ns`、带偏差的交付源戳 `stamp_ns`、按实际曝光换算的单调时刻 `mono_ns` 与帧号。注入时间戳偏差不平移录像 PTS。迟到的旧序号写 `downcam_stale` 并丢弃。预检按源戳回查，正式检测和巡线再核对采集序号与单调时刻。核验逐包对照原始 JPEG、`frames.csv`、每段 MKV 的毫秒 PTS 和计数，输出各读者帧数及其与录像的交集。缺记录、错帧或录像未封口时报错。读者计数为零表示该读者无帧，是否符合本次预期应结合任务判据、复核和重获事件判断。

## 开发机闭环实测

2026-12-25，用 `4e4382e` 机载栈，另从同一提交提取 `scripts/diagnostics/record_downcam.py`。种子 42，refresh 镜头，1920×1200，15 Hz，航高 0.90 m。全程无显示。批内串行，主机还可能同时运行媒体试验和单测。下表“正式”是实际处理图像数，含检测未采纳的帧。“峰值”取搜索期真值相对入点物理锚点的最大沿程位移。搜索配置上限 0.60 m。

| 用例 | 预期与实测 | 峰值 m | 交付 / 丢帧 | 录像 | 预检 / 正式 |
| --- | --- | ---: | ---: | ---: | ---: |
| 断线重获 | 重新采纳，后搜复核，融合落地 | 0.303 | 823 / 0 | 549 | 201 / 24 |
| 欠飞 | 前搜复核，融合落地 | 0.222 | 807 / 1 | 529 | 181 / 24 |
| 无偏 | 直接采样，融合落地 | — | 613 / 0 | 342 | 83 / 44 |
| 过飞 | 后搜复核，融合落地 | 0.287 | 762 / 1 | 490 | 161 / 24 |
| 图像中断 | 预期中止，机载 LAND，无正式采样 | — | 439 / 143 | 178 | 81 / 0 |

四个正常航次各采纳 24 帧，一次修正、匹配、融合与释放。96 个正式样本均可按服务日志对应到曝光时刻的 raw，无旧样本。断线场景包含 1.10 m 间隙，439 帧巡线输入离线复放全部一致。机载采纳 141 次，重获 3 次，其中首次失线和重获发生在 28.33 s 与 29.06 s。寻码开始后采纳 10 次、按已有几何延长 57 次，正式采样期暂停采用。前五例的全部预检、正式检测、巡线图像均在本次录像中找到同源帧。断流例在 29.50 s 进入观察时切断图像，32.93 s 录像告警，33.58 s 寻码失败，38.19 s 确认落地。178 帧仅为断流前录像，`recording_errors` 保留未收到图像的告警。核验可检查已封口前缀的完整性。录像写入失败与其他读者解耦另用[集成测试](../tests/visual_simulation/test_shared.py)注入写入异常，确认保活和灰度读取仍可用。

`verify` 的 `rechecks` 区分停车前曝光但迟到的预检结果。在机载报告的复核时间窗内，能证明曝光与到达均在窗内，且目标 ID 正确的首个可见帧，断线、欠飞和过飞分别为 618、592、560。断线例的 616 帧虽在窗口内到达，实际曝光早于窗口 20 ms，未计入新帧。

## 补充故障组

```bash
d=visual_simulation/local/shared-faults
.venv/bin/python -m visual_simulation.shared plan --only wrong occluded outside lost missed cancel odin > "$d.yaml"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$d.yaml" --output "$d"
.venv/bin/python -m visual_simulation.shared verify "$d"
.venv/bin/python -m visual_simulation.search.score "$d" --output "$d/search.csv"
```

| 用例 | 预期与实测 | 峰值 m | 预检 / 正式 | 录像 |
| --- | --- | ---: | ---: | ---: |
| wrong 错码 | 前搜后换向，耗尽范围后保护降落 | 0.492 | 281 / 0 | 542 |
| occluded 全遮挡 | 前搜后换向，耗尽范围后保护降落 | 0.492 | 280 / 0 | 543 |
| outside 超范围 | 前搜后换向，耗尽范围后保护降落 | 0.492 | 281 / 0 | 544 |
| lost 停车后失码 | 首次复核不可见，后搜重获，融合落地 | 0.312 | 181 / 24 | 512 |
| missed 途中漏检 | 前搜后换向，新帧复核后融合落地 | 0.521 | 264 / 24 | 648 |
| cancel 悬停接管 | 搜索中机载确认悬停，仿真收尾时下发降落 | 0.077 | 115 / 0 | 339 |
| odin 定位中断 | 图像与 raw 不同步，机载保护降落 | 0.075 | 119 / 0 | 304 |

前三例每轮停车复核获得 11–12 帧新图像，目标始终不可见。lost 首次复核的 12 帧均不可见，第二次的第 588 帧可见。missed 在切换方向后的第 715 帧重新确认目标。两例均完成一次正式采样、修正与融合。两批 13 次停车复核的首条状态均能在前 20 ms 内找到同戳控制量和参考。三维速度、跟踪误差峰值分别为 0.0239 m/s、0.0219 m，机载回读限制分别为 0.040 m/s、0.025 m。

## 证据与局限

两批共 12 例，6 例完成、5 例机载保护降落、1 例悬停接管后由仿真下发降落。全部确认落地、解除武装。共交付 8,821 帧，录像 5,520 帧。2,228 帧预检、164 帧正式检测和 439 帧巡线均有同源录像包。Odin 中断例在 32.91 s 进入后搜，33.41 s 因图像与原始定位不同步中止，38.19 s 确认保护降落完成。

本机证据保存在 `agent/codex/sim6/shared/`，两批分别查 `serial/` 和 `faults/` 中的 `runs/batch.json`、`verify.log`、`score.csv`，巡线逐帧复放见 `serial/replay.log`。较早并行试跑也保留在 `trial/` 与 `final/`。其中 3 例因消息频率配置失败未起飞，另 1 例在有多套并发仿真时预检图像中断，1 例主动停止并确认落地。后续测试加入了频率请求重试并减少并发。以上结果不能证明高并发可靠性或实机性能。
