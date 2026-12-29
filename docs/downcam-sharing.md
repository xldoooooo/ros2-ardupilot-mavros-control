<!-- 下视采集、预检与独立消费的维护入口，基准不含飞控或真实设备。 -->
# 共享下视相机

[原生采集](../src/correction_native/include/correction_native/uvc_capture.hpp)保持 V4L2 mmap 读取、归还缓冲区和最新 MJPEG 单槽。每台设备由[共享采集进程](../correction_service/correction_service/shared_camera.py)打开一次。程序只在 Linux 本机传输选中帧，没有面向地面的图像话题。

## 生命周期与隔离

- 校准、巡线、独立录像和手工录像优先加载同一工作区的 `correction_service/` 源码与 `install/correction_native/` 内匹配项目 Python 的扩展。校准仍由已安装的 ROS 入口启动。`bash scripts/diagnostics/runtime_plan.sh camera --check` 分别列出四处静态来源，并单独检查校准安装副本是否过期。
- 首个消费者绑定按设备真实路径生成的 Linux 抽象 UNIX socket，采集子进程优先使用父进程已加载的包和原生扩展目录。其他消费者直接接入。相机不依赖 Tag 作业、飞行节点或巡线先启动。末个连接断开后约 1 秒没有新请求就关流退出。
- [飞行保活](../video_service/downcam_recorder.py)由机载下视服务根据飞控起降状态独立管理。飞行期间以 `gray=False, jpeg=False` 连接，出图后每 0.5 秒只读最新帧头。直线飞行也能提前完成开流和镜头核验。巡线、Tag、录像各自使用原来的读者，关闭录像或写盘失败不会释放保活连接。保活断开后自动重连，首帧就绪后才上报 `camera_held`。
- 使用同一系统用户，逐机核对分辨率、采集频率、内外参、畸变及镜头参数。开流收到首帧、稳定 1 秒后依次写入并核验镜头，排除此前的帧。设备原始单调时间只转换一次，序号、单调时刻、系统采集时刻随帧传递。
- 每条连接按自己的采集时间节拍向前跳过漏掉的周期。每次请求只返回最新一张。相同节拍对齐采集时间，便于复用解码。按需在原图上解码灰度，同一帧只解码一次，进程间传递只读灰度副本。录像仅取原 JPEG。每个读者有独立传输线程，慢读不会持有采集锁或等待队列。长期不读的连接超时关闭。
- [巡线](../line_follow/worker.py)默认 15 Hz，原 120 ms 帧龄限制继续生效。可选同流录像取选中帧对应的 JPEG。[03 机独立录像](record-downcam.md)尽量按源帧率抓取。录制失败或主动停止不影响其他连接。相机错误会报告给活动读者，巡线和有效的预检租约可以重连。持续 2 秒没有可用帧时释放失效的采集端，避免卡住设备。一次短暂丢帧不触发重新开流。
- [轻量预检](../correction_service/correction_service/tag_watch.py)在独立线程全图半尺度解码 36h11，10 Hz，不求解位姿。四角需距最近图像边界至少短边 4%，1920×1200 的原图对应 48 px。这项余量用于减小刚进入视场、悬停微动后又出界的风险。正式检测仍按自己的质量门运行。
- 机载向 `/correction_service/tag_watch` 续租当前 token 和已配置 ID，空 token 或约 1 秒未续租即停止。每张选中的有效图像均以 `/correction_service/tag_observation` 回报该 ID 的可见性。两个话题均为 BEST_EFFORT、深度 1。未解出目标和只解到其他 ID 均回报不可见。过期、倒序和早于租约的图像被丢弃。采集中断或处理异常由显式错误或无新帧超时区分。机载另核对航段、token、原始定位会话及同步。
- [正式校准](../correction_service/correction_service/node.py)按 `detection.processing_rate_hz` 选帧，当前 10 Hz。独立重置 ROI，建立采样起点时间，排除作业前与停稳前的帧。保留 raw 配对、FIRST/NEXT、候选和应用对账。状态中的资源释放指本次作业结束，其他读者可以仍在使用摄像头。预检没有写权限，自动与手动作业及写配置仍使用原 owner 和事务互斥。

## 停止服务与恢复边界

关闭单个相机租约不会给采集进程发信号。若停止的是最初拉起采集进程的 systemd 单元，`KillMode=control-group` 会连同该单元中的采集进程一起终止。独立会话并不改变 cgroup 归属。其他单元中的巡线读者和手动录像检测到套接字断开后约 1 秒重连，再次等待开流和镜头核验。录像保留实际时间空档，设备错误或磁盘错误会告警并停止录像。仍运行的预检线程仅在原租约有效时重新尝试，正式采样失败时上报作业失败，不跨重启拼接样本。校准服务自身重启还会改变实例并丢失内存窗口，不能据此恢复先前任务。维护升级时须先结束所有下视消费者。

开发机测试通过真实本机连接断开模拟采集进程退出，确认同一巡线会话重新接入。录像测试注入一次连接重置，核对 MKV 前后两包与 JPEG 原字节一致，间隔保持 2 秒。未在物理机上执行 systemd 停服或强杀试验。

## 更新与兼容

同步完整 `correction_service/`、`src/correction_native/`、`line_follow/` 及相应诊断脚本，保留逐机标定与现场文件。按[测试与构建指南](../tests/README.md)原生构建 `correction_interfaces`、`guided_interfaces` 和所有消费者，地面站也需要同版生成物。`correction_service/deploy/install_correction_service.sh` 验证校准包 2.1.0、预检消息和状态字段。extnav 事务版本仍为 2.0。自动寻码需服务回报 `tag_search_protocol=1`。旧版独占读取、交接锁和直接启动诊断 UVC 工具均不可与新版共享端混跑。

## 开发机离线验证

2026-12-24，i5-12600KF、OpenCV 4.6.0。用固定种子 41 的 24 张 1920×1200 JPEG 循环，画面包括 15 px 胶带、位置变化的 152 px Tag 和纹理噪声，按 60 Hz 重放。各组预热 1 秒后测约 8 秒。原路径分别直接向巡线或原生正式检测器送 JPEG，省略原来独占交接和 ROS 传图开销。共享组使用实际本机分发协议和[断开连接的 C++ 100 Hz 消费者](../line_follow/bench/consumer.cpp)。它调用生产 Worker 与 Reference，以每拍完成时刻间隔对 10 ms 的绝对偏差统计抖动。

| 负载 | 巡线 Hz / P95 帧龄 ms | 预检 Hz / P95 ms | 正式 Hz / P95 ms | CPU 单核% | RSS 合计峰值 MiB | 周期抖动 P99 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 原巡线 | 15.05 / 7.32 | — | — | 14.44 | 326.2 | 0.066 |
| 原正式检测 | — | — | 10.04 / 103.19 | 37.08 | 228.2 | 0.092 |
| 共享巡线 | 15.05 / 9.17 | — | — | 13.70 | 384.2 | 0.084 |
| 共享巡线和预检 | 14.91 / 7.34 | 9.90 / 12.57 | — | 23.83 | 401.4 | 0.038 |
| 共享巡线和正式检测 | 14.92 / 7.74 | — | 10.03 / 104.20 | 47.33 | 443.2 | 0.065 |
| 全部并发，外加录像和慢读 | 15.00 / 10.57 | 10.00 / 15.68 | 10.00 / 108.17 | 63.68 | 497.9 | 0.060 |

帧龄从模拟采集到各算法处理结束。巡线各组均无超龄或发包丢弃。全并发期间，巡线按节拍取 123 张，跳过 366 张。预检与正式检测各取 82 张，分别跳过 405 张，均命中目标。录像直接封装 MJPEG，492 张、60.02 Hz、无序号缺口、P95 帧龄 0.98 ms。额外读者每张停 220 ms，实际 4.39 Hz，跳过 436 张。低于采集速率的主动跳帧不计作算法失败。上述开销与帧龄支持本机按需拉取，未采用整图 ROS 分发。峰值 RSS 为回放、采集与消费进程之和，包含测试程序和共享库重复计数。回放把采集与 Tag 消费放在测试进程的独立线程，生产通过独立进程运行。

[同帧回归](../tests/correction/test_shared_camera.py)另对比原始 JPEG 与只读灰度路径。5 张图中 4 张为请求 ID、1 张为其他 ID，巡线输出、Tag ID、ROI、角点、位姿和重投影结果逐项一致。实际本机 socket 验证一次解码、多读者、录像退出、错误标定、断流重启及末个读者退出。隔离 ROS 测试验证 ID 变更和预检续租超时。快速取消曾让原生 Odin 接收器在进入 spin 前收到 cancel 后一直等待。改用独立停止标志和有界 spin_once 后，相同测试通过。开发机 400 Hz 合成 raw 在下一拍匹配到 1200/1200 个上一拍样本，接收延迟 P99 0.177 ms，连续启动后立即关闭 100 次的关闭耗时 P99 0.059 ms。

这里没有真实 UVC、镜头控制、机载资源争用或飞行控制输出。正式列只计检测和位姿求解，完整估计、应用和飞行结果需另查隔离 SITL。设备启动、镜头读回、真机长时间录制、热插拔及飞行效果尚未验证。

### 复跑

在仓库根目录原生构建相关包后执行，输出目录需选用空路径。不会启动飞行节点或打开设备。

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="$PWD:$PWD/correction_service:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out="$PWD/agent/codex/downcam-$(date +%s)"
bash line_follow/bench/build.sh "$out"
.venv/bin/python -m line_follow.bench.shared "$out/consumer" "$out/replay" --seconds 8
bash tests/run.sh --group correction
bash tests/run.sh --tests tests/waypoints/test_line_worker.py
```

回放保存每组的 `consume.csv`、巡线 `frames.jsonl` 和总表 `summary.json`。实际设备共享检查入口见[独立台架指南](line-bench.md)。
