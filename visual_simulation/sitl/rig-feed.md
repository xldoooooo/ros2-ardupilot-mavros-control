# 隔离 SITL 多相机采集

从仓库根目录运行。先按[隔离闭环说明](../README.md#本机隔离闭环)构建本机仿真副本和 EGL，安装[巡检媒体依赖](../inspection_media/README.md)。下面使用[两廊短布局](../layouts/pair-closed.json)和 [04 实验](../experiments/inspection04.yaml)，输出到一个新目录。仅用于软件仿真。

```bash
p=.venv/bin/python
out=$(mktemp -d visual_simulation/local/rig-XXXXXXXX)
"$p" -m visual_simulation run --mode sitl \
  --scene visual_simulation/layouts/pair-closed.json --experiment inspection04 \
  --camera-rig 04 --sensors all --backend egl --output "$out"
"$p" -m visual_simulation metrics --record "$out"
"$p" -m visual_simulation workbench --record "$out"
```

按一次 Ctrl+C 请求本轮停止。请等待保护降落、录像核验和日志回拷完成。各环节保留自己的超时，启动器不再在 65 秒后强停。等待期间再次按 Ctrl+C 会强制停止本轮隔离进程，可能丢失未回拷的诊断和未完成的媒体。`profile_run` 收到的 SIGINT 或 SIGTERM 都按此顺序转交本轮命令。再次运行使用新的空目录。

UE 需先准备匹配的协议 2 可执行文件和原生数据，设置 `VISUAL_SIM_UE`、`VISUAL_SIM_UE_DATA` 后选择 `--backend ue`。对照实验保持相同布局、装配、任务和种子。

## 配置和数据流

- 实验可写入 `camera_rig`（预设名用引号，或相对实验文件的 JSON 路径）、`sensors`（`all` 或逗号分隔的 ID）及 `video.backend`。省略装配沿用旧传感器。启动时检查[光学与挂载](../cameras/README.md)，将生效装配保存为 `camera_rig.json`。手动编辑原文件只影响下一次启动。
- 批处理的 `matrix` 可用 `camera_rig`、`sensors` 和 `rig_retention`。内联装配路径相对计划文件。每个组合先应用覆盖，再推导实际帧率和投影模式。装配内容进入续跑摘要，未指定装配的旧批次沿用原输入摘要。
- [下视入口](feed.py)要求一台刚性固定于机体的必需导航镜头。派发巡检须选择所有必需相机，录制下视，并至少有一台必需巡检镜头支持录像与抓拍。04 双侧任务还会验证左右通道、目标和路线。子集测试应关闭业务巡检。
- 下视的物理标定和算法标定分别冻结。修改 `instances[].algorithm` 可模拟标定偏差。每个实例在装配内设定采样频率、畸变模式和故障。旧单路配置若和装配冲突会拒绝启动。EGL 在镜头投影后、JPEG 编码前处理读出噪声和滚动快门。UE 保留收到的 JPEG，不接受这两项二次加工。两端都按实例和曝光时刻计算传输延迟、抖动和丢帧。
- [调度器](rig_feed.py)从 400 Hz 定位采样轴取到达曝光时刻后的首个有效 FDM 样本。60 Hz 物理输入逐条推进植株和关节。同一源样本共用一份状态，额外曝光只读取当时姿态。每台相机独立限制在途工作，包括排队、读回、编码和延迟交付。控制线程不等图像回包。
- 巡检窗口内，登记的录像和抓拍镜头共用一次曝光。非巡检模式下，启用录像或抓拍的镜头计划采集并存原图。仅预览的镜头按订阅出图。落地停桨、控制退出和最后一轮录像结束后，等最后一个图像读者退出，再停止新增曝光。在途请求照常结算。
- 未声明 `rig_retention` 的旧记录保持 `full`。新建标准 04 自动巡检预设默认 `checkpoints`，正式验收、专项压力和数据集显式选 `full`。视觉研究与定位复现可选 `events`，持续保存全部下视和三路录像，其他录像镜头仅在抓拍事件保留原始 JPEG。其余帧仍做解码、尺寸及摘要校验，在 `exposures.jsonl` 标为 `retention=events`，由[媒体索引](../inspection_media/README.md)按序号和 PTS 读视频。该模式不能作为逐帧原件交付。
- 默认编码路径的 `rig_retention: checkpoints` 在多路巡检时将上述内存传递扩至正在录像的下视。导航投递、时钟、图像尺寸和采集频率均保持不变。时间线与曝光索引保留原路径、SHA-256、`jpeg_bytes` 和 `retention`，省略未发生的 `saved_ns`、`write_s`。抓拍时由媒体端落盘并记录实际保存时刻。录像窗口外仍保留下视原片。

- [EGL](../egl/README.md#三路纹理直通录像) 和 [Linux UE](../ue/nvenc/README.md) 直通在实验顶层设置 `rig_video: nvenc`。录像窗内每个 H.264 包都绑定 `h264_sha256`、`h264_bytes`、`keyframe`。按曝光时钟写入 MP4 和逐路索引。只有同刻抓拍和实际 JPEG 读者触发彩色读回，抓拍前不复用旧画面。若 `jpeg_bytes=0` 且 `sha256=null`，`path` 只用于镜头和序号关联，不代表原片存在。
- 窗外只需导航时输出 `mono8`，保留源时刻、光心、`gray_sha256`、`gray_bytes` 和 `retention=navigation`。这些帧不占录像时隙、无像素回放。灰度来自原始纹理，省去普通路径中的 JPEG 量化。巡线与定位继续从同一个共享读者接口取图。

## 磁盘抖动与收尾

对照[三路实测](../ue/throughput.md#需要多快的存储)时，先确认统计范围。订阅可能早于录像，录像缺口包含录制窗口内的上游缺失和媒体入队、编码等后续损失。不能把订阅缺口和录像缺口直接相加。

[空间估算](../capacity.py)按本次选择的镜头和原片保留范围计算。预检逐卷显示累计用量、持续写入量和可用空间。`frames/`、`rig_frames/` 共享一块盘时合计一次。估算不足或读不到容量会提示，原有的空目录、挂载和写入保护仍然生效。手动会话和没有冻结巡检计划的任务按持续订阅一分钟显示，另留时间线、日志、回放和分卷空间。

持续写入量按每个仿真秒内持续落盘的原片和录像估算，不含零星抓拍和录像窗口外的准备、收尾。空余容量无法保证实际写入速度。独立暂存盘的累计量按所有原片留在盘上估算。若分卷转存，峰值还取决于转存速度和已校验分卷的清理进度。

估算采用[双厂对照](../multihall-results.md)的 04 航次。按分卷字节数和封存图片数量折算，EGL 每像素约 0.168～0.184 字节，UE 约 0.379～0.400 字节。分别取 0.19 和 0.40 估算 JPEG 和 MJPEG。H.264 使用各镜头配置码率。多廊巡检按冻结的全航线长度、1 m/s 参考速度（有显式限速时用限速）和每个航点约 3.45 秒附加时间估算录像时长。常驻多轮乘以轮数，导航另加约 19 秒准备和收尾。

未装配的单镜头按最高配置帧率计算，定姿样例按设置的保持时间。OpenCV 的 JPEG 暂用 EGL 压缩量参考，PNG 按未压缩的三通道像素量列出。图像细节、压缩质量、故障和等待会影响实际用量。先用同一后端跑短程复核，估计值不能保证容量足够。

运行时的“在途 / 待写 / 累计缺失”取自各相机自己的计数器。时间线 `capture_status` 按源时钟约每秒记一次，即使本次所有镜头都拒收也会更新。待写只计尚在原片队列中的帧。已登记的丢失单独累计，未订阅时段不算丢帧。查看终态时使用 `rig_capture.cameras` 的全程峰值和最终缺失数。单次采样不能代替录像区间、曝光索引和 PTS 的逐路核验。

同一采样中的 `timeline` 显示时间线待写字节和容量，含正在写出的批次。上次有积压且本次写出行数没有增长时提示“写入未推进”，不改变保护条件。磁盘停写时，直接读取采样的进度输出仍可更新，读时间线的观察端可能滞后。结算时分别列出时间线和曝光索引的异常、拒写行数和已接收但未确认写出的行数。相机缺失为零时仍需检查记录终态。

相机在交付前先检查本路归档队列。队列满时该帧记为 `archive_overload`，下视也不会交付感知。有空位时先交付，再异步保存。全场实测的集中写回曾使 150 张的下视队列饱和，又漏存 167 张。现按[各路频率](../inspection_media/handoff.py)保留 15 秒的队列容量，30 Hz 为 450 张，60 Hz 为 900 张。渲染限额仍按 0.25 秒加模拟传输延时和抖动计算，超载记为 `overload`。录像入队失败另见 `media/summary.json` 各通道的 `overload`。

多路 UE 的下视几何标注在独立 CPU 子进程中计算。它在第一帧前接收同一物理标定和原有场景并预热，之后只收到曝光位姿、时刻和遮挡状态。归档线程逐张等待并写入结果，飞行控制和渲染均不等候标注。`annotation_s` 包含整次调用，`annotation_compute_s` 记录计算时间，`annotation_wait_s` 包含进程调度、传输和序列化。`rig_capture.cameras.down` 给出后两项的毫秒分布。

### 连续分卷

实验顶层 `rig_archive: tar` 配合 `rig_retention: full`。录像窗口内按接收顺序合并多路压缩原片，约 256 MiB、4 秒或 4,096 张即成一卷，停流也提交尾卷。原始 JPEG 不变，卷头存同名索引，卷尾绑定航次、采集会话、装配、布局、计划和已写曝光日志前缀，最终清单 `original-archive.json` 绑定完整曝光日志。抓拍处另保留同刻独立 JPEG，窗口外继续按原路径保存。

[写卷线程](../inspection_media/volume_writer.py)按整批尺寸预留空间，在支持的系统上连续写 USTAR。各路最多 60 秒待归档，三路合计按实际 JPEG 字节计，最多 6 GiB，且不超过启动时可用内存的三分之一，批处理再平分给并行实例。只在积压时占用。达到上限按原门限明确拒收并计缺帧。普通文件归档和录像输入仍各为 15 秒。运行时看 `capture_status.original_bytes_pending`，结束看 `rig_capture.original_volumes`。等待成卷计入归档等待，`saved_ns` 记录数据部分写完的时刻，封卷校验独立进行。

普通帧的 `path` 是卷内逻辑文件名。`exposures.jsonl` 和下视时间线另记 `volume`、`jpeg_offset` 和 `jpeg_bytes`。[按帧读取](../inspection_media/volume_io.py)核对卷头与 JPEG 摘要。离线联合验收复用原验卷器，检查卷结构、整卷及逐图摘要、偏移、解码和尺寸。缺卷、错位、原片损坏均拒绝。卷在航次根目录，独立相机挂载点只承接独立 JPEG。

### 独立挂载点

多相机 SITL 高吞吐采集可在新记录目录内预先挂载独立存储。只挂 `rig_frames/` 时下视仍写记录盘。下视吞吐量较大时可另挂 `frames/`，两个挂载点可位于同一外部文件系统的不同目录。时间线和录像仍写记录盘。启动前和记录器开写时都要求挂载目录为空、设备号与记录盘不同，且路径不经过符号链接。仅挂 `frames/`、两者指向同一目录、混入其他文件或挂载失效时拒绝写入。使用易失存储时需先核算容量，完整校验并转存原片后才能卸载。采集端不联网，不负责挂载和分卷转存。[归档核验](../inspection_media/README.md#从离线分包恢复原片)说明了分卷条件和复查方式。

写入线程使用文件系统缓存。逐张请求内核写回曾使繁忙的固态盘长时间阻塞，现由系统合并写回。这里的写完指数据已交给文件系统，不保证断电持久性。时间线和曝光索引各有 8 MiB 独立队列。结算前等待本轮在途交付和日志写完。实时数据源全部退出后，巡线历史按写入进度分批追加。积压溢出、写入失败或必需镜头异常都会保留错误。

多相机进程把 Python 线程切换间隔限制在一个原生 FDM 周期内，减少竞争时的排队。关闭原生规划器时，时间线 `truth` 记录每次取样间隔内的接收耗时（`tap_read_ns`，扣除等包时间）、定位提交耗时（`odin_submit_ns`）和本次回执处理耗时（`odin_receipts_ns`）。`fdm_cpu_ns` 是该线程的累计 CPU 时间。比较 `dequeued_ns - arrival_ns` 可检查上游排队。日志线程合并已排队的行写入，`timeline_writer.writes` 统计写入批次。

评估多相机 SITL 的实时写入压力时先看 `timeline_writer.live_peak_bytes`。所有实时来源停止后，巡线历史会批量导入，此时可以等待队列腾出空间。`peak_bytes` 覆盖这两个阶段，接近容量不代表飞行中曾经堵塞。检查 `error`、`rejected` 和 `accepted` 与 `written` 的差值。只有总峰值的历史版本可用运行日志抽样核查，无法据此还原实时峰值。

多相机模式把 ArduPilot 运行文件和 ROS 诊断写入本轮隔离的内存盘。正常收尾和受控异常收尾会在进程退出后复制到 `sitl/`、`logs/`，并在 `manifest.json` 的 `runtime_files` 中登记文件数、字节数和错误。强制杀掉隔离进程可能丢失尚未复制的诊断，优先用一次 Ctrl+C。保护降落后用同一帧的着地和停桨状态结算，原始故障仍然保留。

## 订阅

[可选输出](rig_outputs.py)只在本轮私有命名空间内发布，使用 ROS 域 231、仅回环网络和隔离共享内存。实时地址查 `manifest.json` 的 `rig_pipeline.cameras`。不向主机 ROS 图或现场服务转发。

| 开关 | 行为 |
| --- | --- |
| `outputs.ros` | 按订阅发布 `/visual_simulation/<ID>/image_raw` 或 `image_rect`、同路径下的 `compressed` 和同级 `camera_info`。原图像为 BGR8，压缩图保留原 JPEG。各路同一次曝光使用同一时间戳及光学坐标系，CameraInfo 只含算法参数。数字开头、含短横线或以 `id_` 开头的 ID 用 `id_` 加 ASCII 十六进制编码 |
| `outputs.stream` | 只读 MJPEG 路径为 `http://127.0.0.1:<动态端口>/<ID>.mjpg`。每位读者仅取最新帧，分段头含 `X-Sequence` 与 `X-Stamp-Ns` |
| `outputs.preview` | 本机工作台在自己启动的记录内刷新普通空文件 `.preview-<ID>`，5 秒过期。直存录像的通道通过本航次私有 Unix 套接字按曝光身份取最近的 JPEG，每路只暂存 4 帧。错过预览不会重采、补帧或影响录像。批处理不启用实时预览 |

原巡线和 Tag 服务仍沿用虚拟共享下视或 `/correction_service/image_raw/compressed`。真实光心、可见性和生成标签只供离线核验。

## 复核

`exposures.jsonl` 按实际完成顺序写入。用 `session_id, camera_id, seq` 定位，从零计数。跨路按 `exposure_ns` 对齐。下视原片位于 `frames/`，其他原片位于 `rig_frames/<ID>/`，文件名是 `seq + 1` 的七位十进制数。保留 `timeline.jsonl` 的旧 `frames.frame` 从一计数约定，其 `source_frame` 对应曝光索引里的 `frame` 和 `truth.seq`。

| 字段 | 时间轴与含义 |
| --- | --- |
| `source_s`、`frame` | 原生 FDM 秒和源帧序号。同步关节角见时间线 `rig` 流，机体 FLU、弧度 |
| `exposure_ns`、`source_ns`、`sample_delta_ns` | 相对首个有效 FDM 样本的计划曝光、实际取样及其差值。绝对源时基见 `rig_capture.origin_source_ns` |
| `sample_ns`、`stamp_ns`、`t` | 系统时钟拟合的取样时间、可注入偏移的算法时间戳、距记录开始的取样秒数 |
| `fdm_arrival_ns` | 收到实际 FDM 样本的系统时间。业务抓拍同时检查取样时间和实际到达时间，拒绝等待写入的旧曝光 |
| `drive_count`、`physics_ms`、`ue_pack_ms` | UE 多路同一组请求累积的驱动样本数、物理积分和封包耗时。跨过整组丢帧后会补算积压的驱动。同组各镜头共享这些数值 |
| `physics_cpu_ms`、`ue_pack_cpu_ms` | 上述两段的线程 CPU 时间。与实际耗时之差含调度、锁等等待，不能直接归因于某一项 |
| `queued_ns`、`received_ns`、`validated_ns`、`arrival_ns`、`saved_ns` | 系统纳秒的入队、取得 JPEG、解码核验、交付和原片写完。UE 的 `ue_sent_ns` 和 `ue_received_ns` 用单调时钟，不能与系统时间直接相减 |
| `archive_depth`、`archive_wait_s`、`write_s` | 进入写入队列前的积压张数、排队秒数、原片写入秒数。与导航投递时延分开看 |
| `status`、`reason` | `ok` 或 `drop`。源空档、主动中断、模拟丢包、过载、过期、错路和关闭时未到期的帧有独立原因或错误详情。不回填缺失帧 |

`metrics.json` 的 `rig_capture` 逐路给出期望数、解码数、交付数、未订阅数、各类损失、队列峰值、延迟和连续交付间隔分布，`worst` 定位最差时刻及姿态。全程间隔包括采集窗口之间的停顿。业务录像的共同窗口和逐帧 PTS 另查媒体索引。

UE 另核对 `transport.json` 和 `rig_capture.ue_transport`。干净结束时各路 `submitted` 与 `received` 相等，`errors` 和 `abandoned` 为空。`outstanding` 是仍在途的 `pending` 加断开时未应答的各路 `abandoned` 之和。可正确归序的回包只计入 `reordered`。必需相机或无法归属的会话错误会阻止核验通过，选配相机异常单列警告。额外错包和重复包无需虚构缺帧，接收后模拟的丢包只查曝光索引的 `model`。旧版记录需把 `captures.csv` 和曝光索引按会话、相机、序号、源帧和曝光纳秒交叉核对，仅凭旧版 `outstanding` 为零无法排除断连。

离线 `delivery.json` 的 `latency_ms` 从计划曝光计到 UE 回包收齐。SITL 的 `latency_ms` 从实际取样计到交付，包含解码校验。下视算法另有时间匹配和检测耗时，完整回包数不能证明它已用上每帧。

定向测试使用合成数据，覆盖多路阻塞与错路、停飞和媒体收尾、虚拟 Odin 套接字积压及原片一致性，无需启动飞控或 GPU。第二项在独立命名空间内用真实 ROS 2 订阅和 HTTP 客户端校验三路图片、标定及读回字节。系统拒绝创建命名空间时跳过该项。

```bash
bash tests/run.sh --tests tests/visual_simulation/test_{capacity,rig_feed,ue_multicam,ue_record}.py
bash tests/run.sh --tests tests/visual_simulation/test_rig_subscribers.py
```
