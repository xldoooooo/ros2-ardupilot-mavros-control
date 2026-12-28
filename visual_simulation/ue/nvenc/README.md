# Linux UE 三路纹理直通录像

**本机已验证 Vulkan 编码库和旧版 UE 的 6/3/3 Mbps 对照。UE 插件尚待用 5.9 引擎重编并联调。** 已有 Linux Shipping 包只接受 JPEG 协议。新实验在握手时检查能力，旧包会在航次开始前退出。

## 数据流

[实验预设](../../experiments/inspection04-ue-nvenc.yaml)采用 [C4](../throughput.md#如何复跑) 光照及 [04-ue-video](../../cameras/04-ue-video/camera_rig.json) 装配。保留原生下视短曝光、场景、光学处理和同步时钟。下视 1920×1200 @ 60 Hz，左右各 1920×1080 @ 30 Hz，分别以 6、3、3 Mbps 为 VBR 目标。限本机 Linux、H.264、共享下视和 `checkpoints`。全量原片验收仍走原通路。

1. [采集端](../../sitl/rig_feed.py)按曝光请求录像、首帧、灰度和抓拍。协议 2 的 `ready` 声明 `gpu_video=nvenc-v1`。普通 JPEG 请求不含扩展字段。
2. [科研相机](../StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmOptics.cpp)在镜头映射后从最终 BGRA8 纹理复制到本镜头的显存槽位。每路最多八个在途槽位。游戏线程轮询 GPU 栅栏，同镜头按曝光顺序交给工作线程，各镜头可并行。已满时沿用原采集背压。
3. [Linux 模块](../StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmNvenc.cpp)经 [Vulkan RHI](https://dev.epicgames.com/documentation/en-us/unreal-engine/API/Runtime/VulkanRHI/IVulkanDynamicRHI) 取同一设备和命令缓冲。[本机库](bridge.cu)匹配 GPU UUID，通过外部显存 FD 映射到 CUDA，和 EGL 共用 [NVENC 会话](../../nvenc_session.h)。没有逐帧上传 CPU 彩色图。下视在编码前另算全分辨率灰度，普通侧视帧只回传码流。抓拍及真实彩色订阅才读取 BGRA。
4. [协议核对](../transport.py)按每次曝光校验身份及分段长度，顺序为 H.264 Annex B、灰度、JPEG。下视灰度仍占本机回环带宽约 138 MB/s。媒体端校验摘要并封装 MP4，保留时间戳和逐帧索引。抓拍读取同一帧，沿用装配中的 JPEG 质量设置。每轮首帧带参数集和 IDR。缺包、错路、配置不符不得补帧。

## 本机构建与复跑

两部分需分别构建。运行库在本机生成，不随 UE 包分发。Ubuntu 需 NVIDIA 驱动、CUDA Toolkit、`libvulkan-dev`、`libffmpeg-nvenc-dev` 和项目仿真测试依赖。可以用 `CUDA_HOME` 和 `NV_CODEC_INCLUDE` 指定工具包根目录和包含 `ffnvcodec` 的头文件目录。

```bash
bash visual_simulation/ue/nvenc/build.sh
VISUAL_SIM_UE_NVENC_TEST=1 bash tests/run.sh --tests tests/visual_simulation/test_ue_nvenc_gpu.py -s
```

[UE 5.9 工程](../StrawberrySim/StrawberrySim.uproject)需要与源码配套的 Linux Shipping 构建，运行库不能为旧包补上渲染接口。引擎准备见 [Epic Linux 指南](https://dev.epicgames.com/documentation/en-us/unreal-engine/linux-development-quickstart-for-unreal-engine)。沿用[工程打包说明](../README.md)与[容量预留](../../storage.md)，在新目录构建。启动前按[场地说明](../../multihall.md)准备富阳双廊原生数据，将 `VISUAL_SIM_UE` 指向新 Linux 可执行文件，`VISUAL_SIM_UE_DATA` 指向含 `fuyang` 的数据目录。

```bash
p=.venv/bin/python
v=visual_simulation
out="$v/local/ue-video-pair"
args=(run --mode sitl --scene "$v/layouts/pair-closed.json" --camera refresh
      --experiment inspection04-ue-nvenc --sensors all --backend ue
      --rig-retention checkpoints --seed 42 --output "$out/run")
"$p" -m visual_simulation "${args[@]}" --preflight
"$p" -m visual_simulation.profile_run "$out/profile.jsonl" "${args[@]}"
"$p" -m visual_simulation.flight_audit "$out/run" --output "$out/audit.json"
"$p" -m visual_simulation.inspection_review "$out/run" --verify-images --verify-media 08 \
    --with-replay --output "$out/review"
```

核对装配摘要前缀 `ce5c5aa561f8`、设备 `UE Vulkan V2 NVENC`、录像每路 `direct_video`、三路逐帧 PTS、曝光与录像帧数、巡线采纳、校准、净空及控制超期。没有预览订阅时，双廊四个抓拍点应有十二张同刻 JPEG。验收页的完整采集项仍待核。

## RTX 3080 本机对照

两次使用同一 Linux Shipping 包、C4、布局 `dce3d183d0bd`、计划 `18614e3d3cd3`、种子 42 和 `checkpoints`。均经 JPEG 中转，均录制 99.5 秒、解码 5970/2985/2985 帧，零漏帧、零控制超期。资源按 UE 进程存活期各 132 个样本统计，GPU 包含桌面占用。延迟按整段订阅统计，顺序为下视、左、右。

| 指标 | pair09 8/8/8 Mbps | ue633 6/3/3 Mbps |
| --- | ---: | ---: |
| 三路 MP4 合计，MB | 292.37 | 148.85 |
| 平均 CPU 核数，仿真进程树 | 8.84 | 8.89 |
| 整卡利用率均值 | 61.9% | 69.0% |
| 峰值显存，MiB | 5102 | 5134 |
| 图像交付 P95，ms | 65.9 / 69.5 / 75.8 | 80.5 / 82.9 / 91.0 |

两次媒体侧版本和系统背景负载有差异，不能把资源和延迟变化单独归因于码率。后一次仍生成约 7.59 GB 的中间 JPEG，其中大部分只在内存中流转。

新库另以合成 Vulkan 纹理按相同节拍独立运行 99.5 秒。5970 次调度均在 16.67 ms 内完成，11940 帧解码有序。另取既有富阳 UE 航次的 10 秒原片离线编码，实测 6.17/2.97/2.98 Mbps，下视编码前灰度与 CPU 基准逐像素相差至多 1 级。复杂侧景细节可能变软，定点照片仍独立取自原始纹理。两项均未测量 UE 实时渲染和直通编码并行时的负载。
