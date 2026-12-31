# 无界面巡检与云台媒体

本入口在开发机的[隔离 SITL](../README.md#本机隔离闭环)运行。先安装项目 `requirements-gui.txt` 中的 websockets 15 和 PyAV，再用 `bash visual_simulation/build_sitl.sh` 构建[遥测桥](../mavlink_io/README.md)和独立副本。无需 Qt、显示服务、物理相机、现场配置或媒体守护进程。建议单机串行执行，避免编译和多套仿真挤占编码资源。下列目录需为空。

```bash
m=visual_simulation/inspection_media
d=visual_simulation/local/inspection
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/short.yaml" --output "$d/short"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/batch.yaml" --output "$d/full"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/recovery.yaml" --output "$d/recovery"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/failed-video.yaml" --output "$d/failed-video"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/resident.yaml" --output "$d/resident"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/faults.yaml" --output "$d/faults"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/search.yaml" --output "$d/search"
.venv/bin/python -m visual_simulation.inspection_media "$d/short/first-two" "$d/full"/round-{one,two}
.venv/bin/python -m visual_simulation.inspection_media "$d/recovery/recovery" "$d/resident/resident"
.venv/bin/python -m visual_simulation.inspection_media --expected 0D "$d/faults"/{preflight-unavailable,hidden-tag,odin-interrupted,downcam-disconnected,hover-takeover,undeliverable-photo,reject-after-takeoff}
.venv/bin/python -m visual_simulation.inspection_media --require-search "$d/search/capture-before-search"
```

- `inspection: true` 要求 `mode: sitl`、`correction: multi`。先验证单独的[两点档案](profiles/short.yaml)。[十点计划](batch.yaml)按原始业务点号套用 [fuyang 适配](../../config/ground/route_profiles/round2.yaml)，每轮独立启动 SITL、WebSocket、编码和媒体库。两轮间允许复用飞控票据数字，03 UUID 和存储目录必须不同。常驻飞控另用下方计划。
- [异常计划](faults.yaml)先在飞前关闭隔离校准服务，核实未解锁、没有巡检照片或录像帧且只回报一次 0D。飞前虚拟相机仍可产生校准输入，`manifest.json` 的 `frames_sent` 与巡检录像帧数分开核对。其余用例依次遮挡首码、中断 Odin、切断下视和发出悬停接管。首点由机载端到点时触发一次照片，组合结果应为单一 0D。交付故障给第二点超长照片编号，验证生产媒体库在文件名超长时拒绝入库，航点和降落已完成时也应发 0D。最后一例保留物理码和 02，仅在校准表保留 Tag 0。验证起飞后机载端以第 2 点使用未知 Tag 2 拒绝航线，零张照片且最终落地。未到点的预检错误也可生成 0D，须根据 `batch.json` 的原因、采样、融合和照片证据区分。查看 `media/summary.json` 的 landed 可知正常任务是否确认落地，最终保护或清理后是否落地查 `metrics.json` 的 landed。
- [组合寻码](search.yaml)保留前两点和目标位置，第二枚物理码和配置表均沿 +X 移动 0.50 m。机载第一次到达即触发拍照，之后移动寻码、停车复核均不能触发重拍。复核工具加 `--require-search` 检查共享下视、搜索移动、停车复核、拍照时序和每个原始编号的独立归属。
- [复核工具](__main__.py)只读记录，按曝光时间连接动力学真值。它检查 02/03 与照片、抓拍票据、曝光帧、文件摘要及录像逐帧 PTS，报告采集频率、耗时、终态原因和最后的飞控状态。拍摄误差取曝光时 FCU 位置至航点的三维距离。`request_to_09_ms` 从收到机载抓拍请求计到本机对端收到 09。预计终态不符或证据缺失时退出码非零。预期失败另用批次核对具体原因。出现 `dropped` 时，交付可解码但缺段的影片并告警，帧率未达标。

## 按摄像头实例录制

录像索引只记录关联、校验和播放需要的字段。查排队、物理计算、光栅化、打包和写盘等诊断时，按会话、相机和 `seq` 关联主 `exposures.jsonl`，再核对 `frame` 与 `exposure_ns`。历史录像索引中可能也有这些诊断字段。三路录像、原片及索引的[实际写入量](../ue/throughput.md#需要多快的存储)分别计算。

在已有隔离 SITL 批次的 `experiment` 中指定[04 双侧装配](../cameras/04/camera_rig.json)。`camera_rig` 也可填装配文件路径。显式选择 `ue` 时需先准备配套的科研成像端。保留旧单云台入口时省略 `camera_rig`。

```yaml
experiment:
  inspection: true
  correction: multi
  camera_rig: "04"
  sensors: all
  rig_retention: full
  video: {backend: egl}
```

[采集端](../sitl/rig_feed.py)在录制门控打开时登记各路应曝光序号，复用同一份下视或侧视 JPEG。每台相机有独立的乱序缓冲、进程间投递配额和编码队列。[移交逻辑](handoff.py)先核对会话、装配、相机、序号、源帧和样本时刻。[录像器](rig_video.py)按 `outputs` 选择 H.264/MP4 或 MJPEG/Matroska。H.264 的目标码率由 `bitrate_bps` 指定，飞前实际打开 NVENC，若不可用则明确提示并尝试同尺寸的 libx264。MJPEG 直接封装原始 JPEG，码率随内容和 `jpeg_quality` 变化。抓拍的原片与发布副本保留相同字节，`intrinsics.yaml` 对应实际输出图的 K、D 和 `output_mode`，避免重复校正。

机载触发一次抓拍后，[媒体进程](rig.py)选取请求到达后的首组有效同刻曝光。04 的左右原片分别入库，绑定同一事件和同刻下视索引。混合频率时须存在共同曝光时刻，例如下视 60 Hz、两侧各 30 Hz 且相位为零。缺少共同曝光的请求不能借用旧帧。实际 09 仍每点一条，08 仍只有一个录像路径。按 ID 排序，首个必需且同时启用录像与抓拍的巡检相机作为主路。必需路缺失、错路、重复或录制失败会阻止成功终态，选配路问题在 `optional_errors` 中单列。落地结算前持续采集其余可用相机。

每轮以 `media/` 或 `media/round-NN/` 为根。用 `.venv/bin/python -m visual_simulation.inspection_media <记录目录>` [复核](rig_review.py)。

抓拍按动力学样本时刻和收到该样本的实际时刻共同筛选。原片稍后入库时，仍按源曝光及其所属的请求窗口配对。上个检查点没有同刻曝光时，不能借用下个检查点的画面。复核输出中 `request_to_sample_ms` 为触发至采样，`arrival_to_offer_ms` 为各路图像送达至媒体投递，`request_to_09_ms` 为触发至实收回执。各路 `pts_ms` 对应独立录像时间轴。若保护退出后照片才入库，已有原片但未收到 09 的事件列在 `unreported_captures`，不计入交付数。

| 文件 | 关联方式 |
| --- | --- |
| `events.jsonl` | `event_id` 由本轮 03 UUID 和抓拍序号组成。`images` 以相机 ID 为键。`path` 相对整份记录，`original_path` 相对本轮根。左右分别核对 SHA-256、`media_id` 和曝光，`down` 只引用下视帧。实际像素判号结果 `read_from_pixels` 与目标中心可见性分列，仅供离线评价 |
| `cameras/<outputs.path>/frames.jsonl` | `seq` 为相机序号，`frame` 为动力学源帧，`exposure_ns` 为应曝光源时刻，`sample_delta_ns` 为选用样本偏差。保留采样、接收、原片写入、媒体投递及编码提交时刻。视频 `pts_ms` 从本路本轮首个有效曝光起算，按毫秒取整。缺帧留空，解码后核实每帧 PTS 和尺寸 |
| `summary.json` | `photos` 计 09，`photos_by_camera` 计各路照片。`per_camera` 分列期望、收到、投递、写入、解码、丢失、队列和延迟，给出相对路径 `frames_path`、`video_path` 与 `video_sha256`。`source_hz` 使用源时刻，`effective_hz` 使用实际接收时刻 |
| `inventory.json` | 根清单等同主路清单，虚拟下载根为主路的 `public/`。各路清单在 `cameras/<outputs.path>/inventory.json`，配套独立的 `internal/`、`public/`。移动记录后按相对路径读取 |

### 原片保留范围

默认路径的录像和归档并行消费同一张压缩原片。曝光日志负责记录实际归档完成时刻，不在录像索引推断落盘时间。需要顺序写卷时见[全量分卷](../sitl/rig-feed.md#连续分卷)，不更改留存和验收条件。

正式验收、专项压力测试和数据集制作用 `--rig-retention full` 或 `rig_retention: full`，保留所有原始图像。视觉算法研究和定位故障复现可选 `events`，保留下视全部 JPEG、侧路抓拍原片和各路完整录像。侧路录像区间内的其他 JPEG 在内存验签后交给编码器，`retention: events` 的记录只保证抓拍处有同名文件。其余曝光对照 `exposures.jsonl` 的摘要，用 `seq` 找到 `pts_ms` 后查录像。此模式无法重新逐张核验所有侧路 JPEG 的字节，不能替代全量原片交付。

新建 04 自动巡检预设默认使用 `rig_retention: checkpoints`，适合日常开发、功能回归和参数对照。须启用多路巡检并开启下视同步录像。录像窗口内，每路按装配原尺寸、原频率实际曝光并交付。默认路径中标为 `retention: checkpoints` 的原始 JPEG 通过内存传给录像器，记录逐帧 SHA-256 和 `jpeg_bytes`。仅在抓拍处写回同一曝光的下视及双侧 JPEG。三路原片必须可读且符合摘要。未录像的镜头和录像窗口外的下视仍按 `full` 落盘。

[Linux EGL 直通](../egl/README.md#三路纹理直通录像)使用 `inspection04-nvenc`，[Linux UE 直通](../ue/nvenc/README.md)使用 `inspection04-ue-nvenc`。每路直接收 H.264 Annex B，核对包摘要、关键帧和参数集后封装 MP4，不二次编码。普通帧可无 JPEG，`jpeg_bytes` 为 0 且 `sha256` 为空值。抓拍仍须交付三路同一时刻的独立原片。记录按帧绑定 `h264_bytes` 和 `h264_sha256`，这两项针对封装前的压缩包。录像窗外纯导航帧只核灰度摘要格式、尺寸、时刻和序号，不作影像回放。灰度摘要不用于填补录像或抓拍缺口。

复核时对照曝光日志和录像逐帧索引，再解码检查全部 PTS、尺寸及计数。UE 观察导出的 `events_only` 统计走内存的曝光，抓拍原片的字节核验由本模块独立执行。两个精简档沿用历史报告字段 `stress_only: true`，表示采集完整性待核。`valid_originals` 只统计检查点标牌。两个精简档均不能替代全量验收或任意时刻的侧路原片取证。下视逐帧算法回放可用 `events` 或 `full`，`checkpoints` 仅保留部分下视原片。

### 从离线分包恢复原片

全量记录可将部分 JPEG 无损转存为具名 USTAR 分包。记录目录仍需保留 `manifest.json`、`exposures.jsonl`、`original-archive.json` 及其列出的每个 `b-images-*.json` 索引。分包不必同时在场。将要核验的原名 TAR 放在本机，使用 Ubuntu 的项目 Python 运行[原片工具](originals.py)。下面的文件名和序号应换成本轮清单中的值。

```bash
record=/data/record
archive=/data/archives/b-images-example-001.tar
.venv/bin/python -m visual_simulation.inspection_media.originals verify "$record" "$archive"
.venv/bin/python -m visual_simulation.inspection_media.originals restore "$record" "$archive" --camera gimbal_left --seq 42
.venv/bin/python -m visual_simulation.inspection_media.originals restore "$record" "$archive"
```

`verify` 只读。两种操作都会校验整份记录的本地索引和曝光日志，再核验指定包的全部字节、交接说明、索引副本和逐张原片的 SHA-256。只接收清单登记的普通文件，拒绝越界路径、重复项、链接及额外内容。工具仅访问本机文件，无网络传输。

在 Windows 上，原片核验和 UE 离线回放导出只读取可信本地目录。读取时逐级检查目录、普通文件和打开的文件标识，拒绝 UNC 路径和重解析点。请在核验期间保持目录不变。恢复原片请在 Linux 上操作，恢复依赖目录文件描述符及禁止跟随链接的打开方式。

`restore` 默认恢复此包全部缺片。仅给 `--camera` 选择该相机，单独给 `--seq` 选择包内各相机的同号曝光。序号从零起算，上例恢复到记录目录的 `rig_frames/gimbal_left/0000043.jpeg`，下视则写入 `frames/`。所有选中路径在创建文件前先核对，已存在的同内容文件跳过，同名异内容保留并报错。输出汇总的 `verified` 是整包原片数，`selected`、`restored` 和 `skipped` 分别计入选、补回与跳过的张数。恢复后可照常使用本机原片。

如果存储空间紧张，可以直接传原名 TAR 所在的文件夹。验证器逐卷读取清单内全部数据，在本次进程内复用校验结果。现场仍需保留抓拍原件及相应曝光的本地 JPEG。只有文件缺失时才查分卷，损坏的本地文件或路径别名会报错。回放摘要的 `verified_from_archive` 单列从分卷核对的原片数，已计入 `verified_originals`。

```bash
.venv/bin/python -m visual_simulation.inspection_media "$record" --original-volumes /data/archives
.venv/bin/python -m visual_simulation.inspection_review "$record" --output /data/new-review --original-volumes /data/archives
.venv/bin/python -m visual_simulation.ue.record "$record" --output /data/new-replay --original-volumes /data/archives
```

若各卷位于不同介质，Python 接口 `originals.verify_volumes(record, volumes)` 接受按清单顺序依次提供本地路径的迭代器。取下一卷前已经关闭上一卷。完成后把返回对象作为 `originals=` 传给 `inspection_media.__main__.verify`、`inspection_review.generate` 和 `ue.record.export`。单独的清单、先前的校验收据均不能替代这一步。

允许在曝光日志仍在增长时把已封存的原片交接为分卷。此时每卷描述与卷内 `handoff.json` 同时写 `exposures_prefix_bytes` 和 `exposures_prefix_sha256`，绑定截至完整换行的日志前缀。每条分卷曝光都须在前缀内。结算后的总清单始终绑定完整日志的 `exposures_sha256`。

若原包已由 Ubuntu 存放在 HZ 的 `F:\UE\Exchange\Task9\from-ubuntu`，可在获准使用双机直连网线时先运行[单文件交换工具](../ue/exchange.py)。用可信本地记录的清单读取已知 SHA-256，再按同名文件回取。此步骤需要通过[有线连接和主机预检](../ue/README.md)。`record` 沿用上面的本机记录目录。

```bash
name=b-images-example-001.tar
sha=$(.venv/bin/python - "$record" "$name" <<'PY'
import sys
from pathlib import Path
from visual_simulation.inspection_media.originals import load_archive

entry, = (p for p in load_archive(Path(sys.argv[1])).archives if p["name"] == sys.argv[2])
print(entry["sha256"])
PY
)
archive="visual_simulation/local/ue-exchange/from-ubuntu/$name"
.venv/bin/python -m visual_simulation.ue.exchange pull --own-archive "$sha" "$name" &&
    .venv/bin/python -m visual_simulation.inspection_media.originals verify "$record" "$archive"
```

`--own-archive` 仅接受一个小写 `b-images-批次-NNN.tar` 文件名和 64 位小写十六进制摘要。HZ 原件须先匹配该摘要，本机临时下载复核通过才会发布。同名同内容直接复用，异内容拒绝覆盖。普通 `pull` 继续只从 `from-hz` 取件。下载后可直接核验，或按上面的 `restore` 命令将所需原片补回记录目录。

### 在存放原卷的主机核验

全量 SITL 航次已结束且分卷带有航次、采集会话、场地、装配及计划身份时，可以只把请求送到原卷所在主机。保留每一卷、每张本地抓拍和完整曝光日志。旧卷缺必要字段、接收端不受信任、需要完整回取或无法取得独立摘要时，仍按上文逐卷取回核验。按需恢复单帧也仍要先验整卷。

1. 在 Ubuntu 生成请求并记录程序打印的 SHA-256。通过获准的具名交接目录发送请求，经独立的已核实协作通道告知对端文件名和摘要。请求只含身份、尺寸、摘要和有序卷描述。
2. 接收端使用同版本的 [核验器](volume_report.py) 和 [USTAR 读取器](originals.py)。仅验卷时，可把这两份源码放入独立目录的 `visual_simulation/inspection_media/`，两层各置空的 `__init__.py`。在该目录的包根下调用 Python 3.11+、NumPy 和 OpenCV。按磁盘与 CPU 余量指定 `--jobs`。每卷一次流式读取，核对 USTAR、交接单、内嵌索引、整卷和单图摘要，逐张解码并核对尺寸。进度在 `partial.json` 和 `partial-2.json` 间轮换，避免断线时覆盖上次已确认的文件。续验时另选新输出，用 `--resume 最后收到的断点文件 同行摘要`。先处理欠缺卷，按清单顺序保留已验进度。最终仍须复核所有复用卷的字节摘要。
3. 接收端仅返回小报告及必要的失败样本，另经已核实通道确认**报告文件**的 SHA-256。发送端拒绝缺卷、卷序改变、请求或核验器错版、逐图结果不符、本机抓拍缺失或曝光缺项。报告可证明原片归档的核对情况，丢帧和业务失败仍按各自证据判定。

```bash
# 发送端
.venv/bin/python -m visual_simulation.inspection_media.volume_report request "$record" job.json

# 原卷所在主机，使用本机 Python 路径
python -m visual_simulation.inspection_media.volume_report inspect job.json "$volumes" receipt.json \
  --sha256 "$job_sha" --jobs 4

# 发送端，一次核对并生成媒体报告、验收页与 replay/。指定本轮预期业务终态
.venv/bin/python -m visual_simulation.inspection_review "$record" --output "$new_review" \
  --original-report receipt.json "$receipt_sha" --verify-media 08 --with-replay
```

只验原片可用 `volume_report verify "$record" receipt.json --sha256 "$receipt_sha"`。单独运行媒体核验或 UE 回放导出也可用 `--original-report 文件 摘要`，与 `--original-volumes` 二选一。不要把收到的报告自行求哈希后当成交接方的独立凭据。该机制依赖可信验卷端和交接通道，无法代替对不可信来源的本地实物核验。

多件交付可用 `python -m visual_simulation.ue.exchange push --task 10 文件名1 文件名2`，或在同一 `with exchange.Batch() as batch` 内向 `exchange.transfer` 传入 `batch=batch`。严格检查每个具名文件、专线与主机身份。断线后下一件重新预检，回执丢失时先查同名件，禁止自动重发。取回自己的原卷仍按单件指定独立摘要。

### 多路写入积压

每路归档和录像队列各按 15 秒的采样数限制。媒体在渲染前登记应收序号，故 `pending_capacity` 还包含渲染限额、一张正在写入的原片和一次预登记。检查 `per_camera` 中的 `pending_peak`、`queue_peak` 及 `losses`。录像区间内，已保留的原片仍可能因移交或编码失败而缺少录像。区间外的导航曝光也有独立的缺失计数。只在同一会话、相机和曝光序号范围内比较。

## 同一飞控多轮起降

[常驻十点计划](resident.yaml)在同一 SITL、MAVROS、机载控制、地面控制器、校准服务、Odin 会话和本机上位机进程内飞两轮。每轮重新订阅专用服务、收取新 02/03，使用新票据、媒体库、编码器和输出目录。整段真值、下视和控制记录沿同一条时间轴连续采样。云台录像每轮从 PTS 零开始，[工作台](../workbench/gimbal.py)按曝光时刻切换文件，轮间无曝光处留空。

给 `experiment` 设置 `inspection_rounds` 列表可指定顺序。默认空列表保留单轮行为。[恢复计划](recovery.yaml)连续执行下列后三种场景，第二轮明确失败，第三轮另发新指令。批次按计划核对 `["08", "0D", "08"]`。传输故障不能用同轮的 08 代替，任一意外飞行错误会中止后续架次。

| 场景 | 真实执行与验收 |
| --- | --- |
| `normal` | 逐点交付照片并核对成品录像 |
| `reconnect` | 07 后持久化终态并关闭 WebSocket，从该轮待发记录重连补发一次 08，确认 03 没有重复执行 |
| `failed_photo` | 仅截短隔离收件箱中的最后一张照片，保留原长度和摘要，生产入库校验应拒绝，已送达照片保持有效 |
| `failed_video` | 编码器正常收尾并逐帧核对原件，仅向接收副本写入前 32 字节，实测解码失败后禁止发布录像，保留已交付的照片 |
| `late_photo` | 末图原片先入库，等成品录像回报 08 后再校正并交付末图，只补发所属 03 的 09 |

[复飞检查](rounds.py)要求上轮已可靠落地停桨，飞控端点、控制权、Odin 身份、最终样本和修订号均可确认。通过隔离服务按实例和修订号清空校准滑窗并读回，保留有效的 extnav 修正。再次起飞前重复飞前门控。查看 `preflights`、`inspection_reset` 事件、`manifest.inspections` 和各轮 `media/round-NN/`。聚合的 `inspection.terminal` 是末轮终态，`inspection.terminals` 是完整序列。

离线接口 `verify(folder, expected, require_search=False)` 接受记录目录 Path 和预期末轮终态。多轮按计划分别核验身份、时序、媒体与落地，返回全轮 `command_ids`、末轮 `command_id`、逐轮 `inspections` 和最低实测 `effective_hz`。单轮保留原有结果字段。

## 数据边界

[Inspection](__init__.py)只在网络、IPC、进程空间隔离且 ROS 域 231、LOCALHOST 校验通过后运行。它监听机载视频控制、抓拍和任务状态。仅原实验驱动提交航点。媒体子进程通过独立队列接收曝光和任务事件，没有 ROS 控制权。任务预检查验 WebSocket 两端的回环地址、端口和本轮子进程 PID。禁用代理和外部传输。观察端查看 `media/public` 下的文件，路径按该目录为虚拟下载根解析。无 FTP、远程上传、RTSP 或现场地址。

- [peer.py](peer.py)在本次仿真专用回环端口完成订阅和真实 WebSocket 收发。复用地面站解析器与适配器，校验主题、编号、UUID、类型及内容。修改模拟业务输入时，在场景航点填写 `index` 和可选 `photo_no`。编号默认值取 index，文件名对 photoNo 独立转义。模拟上位机只允许本轮 02 和 03，连接断开后允许同端点重连补发一次，不重复执行。此入口没有接入现场端点，也不恢复旧进程的待发终态。
- [gimbal.py](gimbal.py)按 SITL 时间以 `gimbal_fps`（默认 30 Hz，也可选 60 Hz）生成 1920×1080 相机。按曝光时刻解析场景内运动与显隐的轴对齐盒体，使用朝 −Y 的实体标牌和 `world.cameras.gimbal` 外参及水平视场角，独立于下视。曝光只取实际物理样本。目标可见表示标牌中心在图像内且未被前景挡住。当前为固定朝向、无畸变、简化表面遮挡的合成镜头，未标定实机光学、运动模糊或云台响应。沿用协议对 cameraAngle 的处理。
- 多镜头抓拍由 [PlateReader](gimbal.py) 直接半尺寸解码 JPEG，整幅搜索白色数字区。按全图 Otsu、灰度 235 以上高亮区依次尝试。两者均未读出时，在两条分割线中间再分一次，处理蓝色标题栏并入白纸、纸面又低于高亮区的情况。各次都取原始灰度的四边形透视校正结果，在相同的整套编号模板上计算相关性。模板中心化后批量排序，获胜者仍须满足 OpenCV `TM_CCOEFF_NORMED > 0.5`。不按航点缩小模板表，匹配结果在读号后与任务要求核对。原图测角另见[固定机位核验](../ue/landmarks.md)。
- [storage.py](storage.py)将同一曝光的 MJPEG 包用于抓拍和录像输入。生产 [CPU 中继](../../video_service/relay_cpu.py)从管道编码 H.264。照片走 [MediaStore](../../video_service/media_store.py) 原片哈希核验、入库和校正。处理结果必须可读才交给[状态投影器](../../ground_station_core/upstream/status_projector.py)。未加载样片插件。[worker.py](worker.py)在完成航点、可靠降落、实际照片回执和录像逐帧验证后送出 08，失败走 0D。迟到照片仅延迟本机校正和回报，未覆盖现场 FTP、机载补传和超时后重建。

[生产通信服务](../../ground_station_core/upstream/service.py)的 07/09 待发队列在内存中，08/0D 另存待发清单，同 URL 和编号才能恢复。仿真端没有读取生产清单的权限入口，只在存活的本机服务内读取本轮未送达的终态。原始收包日志保留所有重复，复核对 07、08、09、0D 仅合并全部字段和时间戳都相同的传输重试。两条内容不同的终态会导致复核失败。连接边界不保证网络恰好一次，仿真未验证重启或断电恢复。

## 证据目录

每轮 `media/` 独立保存 `route.json`、`profile/`、`wire.jsonl`、`terminal.json` 和 `summary.json`。消息按接收端记时。终态先落盘，收到本机对端的观测后标记 delivered，协议没有业务 ACK。`gimbal.jsonl` 保存帧号、真实位姿、FDM 源秒、采样与到达纳秒、编码完成时刻、视频 PTS 和入镜目标。`inventory.json` 把成品与原图、03、飞行票据、抓拍事件和曝光关联。原片在 `internal/`，成品在 `public/`，另保留 `projector.log`、`relay.log` 等诊断文件。

旧单轮记录仍按原位置加载。早期 `status` 未存 `on_ground` 时复核保留空值，成功任务仍须有解除武装和可靠降落回执。新常驻记录必须逐轮看到落地标志和停桨。没有逐帧管道日志的旧版只报告合并的 JPEG 与写入耗时。

## 编码积压和耗时

按[旧版双相机第一轮](../integration-results.md)录像起点对齐 30 Hz 时隙，135 个缺失时隙均能找到 FDM 样本。47.03～52.10、64.10～65.13、81.67～89.07 秒分别缺 39、7、89 帧。最后一段及前 2 秒、后 1 秒内，渲染中位数 9.29 ms，JPEG 加写入中位数 35.37 ms，两者合计均值 47.26 ms。旧日志不能进一步区分编码与管道阻塞。

[独立写线程](pipe.py)接收有界 JPEG 队列，保留曝光顺序和原始 PTS。压缩包保留 150 帧空间，覆盖历史单段缺失 89 帧及旧队列 30 帧余量。写端持续阻塞时仍可能达到上限。采样路径投递位姿与草莓场景的源驱动，曝光排队达到 30 帧时保留抓拍机会并对缺帧计数。不会补帧或重写时间轴。

EGL 云台创建时提前加载[本地中继](relay.py)，首个数据包到达后才开始计输入超时。生产 CPU 校正器按可用核心数，在 30 FPS 最多用 4 线程，更高帧率最多用 12 线程。[照片处理](storage.py)与渲染并行，保留同一次曝光的 JPEG。最多一个抓拍任务在后台校验，下一次抓拍及终态交付前由[事件线程](worker.py)按顺序收取结果。入库失败仍按原规则报告。

- `gimbal.jsonl` 记录曝光与调度时间、待处理队列深度、生成耗时、JPEG 耗时和字节数、写队列深度与投递耗时。
- `pipe.jsonl` 按帧号及 PTS 记录等待、写管道耗时、完成纳秒和当时可见的 MP4 文件长度。编码器内部有缓冲，此长度不能证明对应帧已经落盘。
- 各轮 `summary.json` 分列 `source_drops` 与 `overload`，记录队列峰值、照片入库及处理、录像排空及 fsync、解码、入库和就绪时间。可播放缺段明示告警。按源时钟统计的有效帧率应另与 `dropped`、实时倍率及交付延迟对照。

## 常驻、故障与独立成像验收

[resident.yaml](resident.yaml) 在一个案例内执行两次十点巡检。[recovery.yaml](recovery.yaml) 在同一会话内先断线补发，再截断最后一张入库照片，第三次推迟最终 09 到 08 之后。[rounds.py](rounds.py) 要求上一轮接地停桨、原飞控与服务端点仍在、修正最终样本及 Odin 会话匹配。只清空采样窗口，保留已经生效的定位修正。每轮重新下达 02、03，生成独立 UUID，校验航点任务票据单调增加并按 `media/round-NN/` 保存媒体、回执与航线。目录中的照片编号可以跨轮重复。对所有轮次核查 `terminals`，只读最后一次终态会遗漏中间的失败。

```bash
v=visual_simulation
d="$v/local/resident-$(date +%s)"
.venv/bin/python -m visual_simulation batch "$v/inspection_media/resident.yaml" --output "$d"
.venv/bin/python -m visual_simulation.inspection_media "$d/resident"
.venv/bin/python -m visual_simulation workbench --record "$d/resident"
```

业务照片只携带曝光秒数与帧号。回放按所属轮次、票据和曝光关联相机元数据。目标中心是否被挡只参与独立评价，不能改变抓拍或业务回执。复核先验证文件、解码尺寸、时间戳与身份，再判定目标入镜。可用 `.venv/bin/python -m visual_simulation.campaign occlusion` 生成反例计划，执行方式见[批次说明](../phase2-results.md)。该例要求正常交付，但视觉上应被判为未通过。[录像接收故障](failed-video.yaml)保留发送端原件 `processing.mp4` 与接收端残片 `received.mp4`。复核时要求前者可逐帧解码且摘要、尺寸和 PTS 均正确，后者能复现解码错误且未发布录像。该例验证本机模拟接收链路的拒收和续轮。未验证生产端跨进程恢复、录像重建或真实上位机互通。

[mixed.yaml](mixed.yaml) 在 02 中只发送两个原始点。第一点由 [mixed 适配](profiles/mixed.yaml) 改为普通点，之后插入 Tag 0 纯校准点，末点兼有巡检、校准与寻码。场景中 `inserted: true` 描述预期插入后的执行副本，不进入 02。适配由生产 `adapt_route` 执行。复核要求三航点、两次融合、一张照片，并用时间线核实抓拍早于实际搜索移动。
