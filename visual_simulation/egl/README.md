# 无显示 EGL 多相机核验

[原双路入口](__main__.py)使用 `Factory` 和旧场景外参。传入 [相机装配](../cameras/README.md) 后，[RigCamera](__init__.py) 按实例 ID 接收相机光学系到世界 ENU 的最终刚体变换。下视、左右云台和场地相机分别进行投影、深度测试和读回。每个源状态只推进一遍植株物理、上传一份器官表。

## 在仓库根目录复跑

使用有桌面 OpenGL、EGL 设备扩展和硬件驱动的 Linux 主机。修改 C++ 或绑定后重建。输出目录须为新路径。

在 HZ 的 WSL2 Ubuntu 中，使用系统 Mesa 的 D3D12 驱动。运行前设置下列变量，隔离 SITL 只在显式选择 `d3d12` 时继承这两项。其他 Linux 主机沿用原驱动。用下文的 GPU 测试确认实际渲染器，默认设备可能是 CPU 的 `llvmpipe`。EGL 不依赖 Vulkan，不能据此判断 Linux UE 的兼容性。

```bash
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME="RX 9070 XT"
```

```bash
bash visual_simulation/egl/build.sh
p=.venv/bin/python
mkdir -p agent/codex
d="$(mktemp -d agent/codex/egl.XXXXXXXX)"
"$p" -m visual_simulation.layout --farm fuyang --aisles 5 --output "$d/hall.json"
render_egl() {
    env -u DISPLAY -u WAYLAND_DISPLAY "$p" -m visual_simulation.egl "$@"
}
render_egl --scene "$d/hall.json" --camera-rig 04 --checkpoints --output "$d/views"
render_egl --scene "$d/hall.json" --camera-rig 04 --count 600 --output "$d/drive"
render_egl --scene strawberry_jiande --camera-rig 04-fixed --sensors down,gate --output "$d/subset"
render_egl --scene strawberry_fuyang --count 90 --output "$d/legacy"
```

默认的 [镜头与队列测试](../../tests/visual_simulation/test_egl_rig.py) 只跑 CPU。已构建原生模块的 GPU 主机可显式打开倾斜视角回归，核对原始 BGR 上的胶带、Tag 白边、隐藏印纸、立体遮挡和恢复。

```bash
env -u DISPLAY -u WAYLAND_DISPLAY VISUAL_SIM_EGL_TEST=1 \
    bash tests/run.sh --tests tests/visual_simulation/test_egl_rig.py
```

替换为 `--farm jiande` 可复跑建德。双路可选 `01` 或 `03`，四路用 `04-fixed`。`--sensors` 只选择已启用的实例，省略即采集全部启用项。多路模式的 `--count` 数源记录行，原双路模式数图像对。

| 多路输入 | 时间和用途 |
| --- | --- |
| `--checkpoints` | 在每个计划拍照点与校准点独立静态成像。帧号对应航点编号，序号按选中的工位从零连续编号。每点重置云台，植株保持初态，所有曝光时间为零。两侧目标核对深度模板和 JPEG 实读编号，下视核对物理 Tag 的 ID 与有序角点 |
| `--count 600` | [演示驱动](../factory/evaluate.py)每秒 60 个源状态，600 行覆盖半开区间 `[0,10)` 秒。按装配中的帧率和相位调度，30 Hz 每路 300 张，60 Hz 每路 600 张 |
| `--replay path/demo.jsonl --start 0 --count 600` | 与同名 `.bin` 配对，沿用 [UE 状态读取](../ue/multicam.py)。按源序列预热云台并载入每帧实际器官增量，跳过物理重算。第一条选中记录作为曝光时基。只有富阳旧单廊允许无场地标记的原始记录 |

源时钟不足以区分同一路连续两次曝光时显式报错。输出含冻结的 `camera_rig.json`、逐路原始 JPEG、逐曝光 `delivery.jsonl` 和汇总 `bench.json`。同一时刻不同镜头的 `group_ms` 指同一组采集耗时。按相机分配单独的 JPEG 写入线程，每路最多两个未结算任务，离线满队列会等待。计时包含状态读取、成像、编码、解码和文件写入，排除建场、设备预热和输入文件摘要。统计的 `unpaced_fps` 仅代表离线吞吐。预览、录像和模拟传输由 [SITL 数据链](../sitl/rig_feed.py) 处理。

## 模型边界

- [镜头](lens.py)按生效 K 和 D 投影。`raw` 对扩大的针孔图做一次逆映射，`rectified` 要求输出 D 为零。曝光比例为 `exposure_us / 8333.333 × gain × 2^(reference_ev − 基准)`，refresh 基准 −7.9，其余 −8.65。采用相对 6500 K 的三波长黑体近似与 2.2 伽马响应。没有曝光期运动积分。
- 正光圈数启用深度读回、薄透镜弥散圈和 1 至 16 像素分档高斯模糊。未配置有效感光宽时假设 6.4 mm。该近似不能模拟遮挡边缘的完整光束传播。畸变、调色和景深会增加耗时。实时入口可用 `defer_lens=True` 将这些 CPU 工作留给对应编码线程，随后只执行一次滚动快门和读出噪声。
- 地坪与同高的胶带、纸张、污损、遮盖在深度测试下按材质顺序合成颜色，再由原始地坪几何写一次深度，避免各个三角形独立舍入导致斜视时断线。抬高的纸张及立体物体保留各自的几何深度。修改或更新 `device.cpp` 后必须重建本机模块。
- [原生绘制](device.cpp)保留独立颜色、深度和可见性检验。距离机体沿 X 不超过 0.30 m 的近邻镜头共用该源状态下、以机体为中心的 4 m 灯光阴影图。每排两侧按层分带，单带 128 像素，高度受设备纹理上限约束。单视锥内最多为 255 个牌面分配模板值。深度模板只说明编号中心未被遮挡，属于离线评分信息。实际读号用 [PlateReader](../inspection_media/gimbal.py)，输入为 JPEG 和全部待选编号。

## 三路纹理直通录像

Linux NVIDIA EGL 主机上，日常 04 巡检可选 [inspection04-nvenc](../experiments/inspection04-nvenc.yaml)。[原生模块](device.cpp)使用 [NVENC](nvenc.h) 直接注册 OpenGL RGBA8 纹理。三路各自使用装配中的宽高、帧率和目标码率，无 B 帧或前瞻，每轮首帧强制 IDR。取景、植株物理、曝光时钟及标定沿用原输入。渲染后有一次显存内复制。普通录像帧只把压缩包交给媒体进程，下视另读回全分辨率灰度。

需要 Linux NVIDIA 驱动提供 OpenGL 4.3、H.264 NVENC 和足够的并发会话。按上文安装 EGL 依赖，另安装 Ubuntu 的 `libffmpeg-nvenc-dev`。构建机也可将该包解到 `visual_simulation/local/egl/nvcodec` 供本机使用。普通 EGL 构建不依赖该包。驱动、装配或编码不适用时会明确报错，使用原实验可继续运行旧路径。

```bash
bash visual_simulation/egl/build.sh --nvenc
env -u DISPLAY -u WAYLAND_DISPLAY VISUAL_SIM_EGL_TEST=1 VISUAL_SIM_NVENC_TEST=1 \
    bash tests/run.sh --tests tests/visual_simulation/test_egl_rig.py
```

按[隔离闭环](../README.md#本机隔离闭环)准备本机软件栈。下例生成 60/30/30 Hz 装配，目标码率分别为 6/3/3 Mbps。仅修改下视频率并保留原码率的对照用 [04-mixed](../cameras/README.md#异频对照)。每个航次选择一个新的输出目录。

```bash
p=.venv/bin/python
v=visual_simulation
out="$v/local/egl-video-demo"
"$p" - "$out/04-video.json" <<'PY'
import sys
from pathlib import Path
from visual_simulation.camera_rig import editable_rig, save_rig
from visual_simulation.ue.StrawberrySim.Source.storage_guard import reserve

path = Path(sys.argv[1])
rig = editable_rig("04")
rig["rig_id"] = "inspection-04-video"
for lens in rig["instances"]:
    down = lens["role"] == "navigation"
    lens["fps"] = 60 if down else 30
    lens["outputs"]["bitrate_bps"] = 6_000_000 if down else 3_000_000
with reserve([(path, 1000000)]):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        raise FileExistsError(path)
    print(save_rig(rig, path)["rig_hash"])
PY
args=(run --mode sitl --scene "$v/layouts/pair-closed.json" --camera refresh
      --experiment inspection04-nvenc --camera-rig "$out/04-video.json" --sensors all
      --backend egl --rig-retention checkpoints --seed 42 --output "$out/run")
"$p" -m visual_simulation "${args[@]}" --preflight
"$p" -m visual_simulation.profile_run "$out/profile.jsonl" "${args[@]}"
"$p" -m visual_simulation.inspection_review "$out/run" --verify-images --verify-media 08 \
    --with-replay --output "$out/review"
```

- 单独核查 `manifest.json` 中的采集缺失、录像期望数、提交数、实际解码数和控制审计。页面只把有效抓拍计为原片。`checkpoints` 不支持逐像素重跑整程巡线，完整采集项仍待核。
- 本选项只适用共享下视、所有启用相机均录制 H.264 且取景后无需 CPU 镜头处理的装配。非零读出噪声或滚动快门、需要畸变重映射、景深或曝光响应变换时保留普通 EGL 实验。没有额外模拟运动模糊。旧 UE 运行包仍返回 JPEG。新插件的协商与复跑见 [Vulkan 直通](../ue/nvenc/README.md)。
- [队列和索引](../sitl/rig-feed.md#配置和数据流)区分抓拍原片、逐帧 H.264 录像和仅用于导航的灰度数据。控制输入不经有损录像回解。改变码率不会改变下视灰度或抓拍的 JPEG 质量设置。

### RTX 3080 双廊对照

Ubuntu 本机按上面的富阳双廊、种子 42、`checkpoints` 配置实测。下视 1920×1200，左右各 1920×1080。三轮均从三个 MP4 实际解码得到 5940、2970、2970 帧，录像约 99 秒，零缺帧。表中码率按下视、左、右排列，单位 Mbps。

| 路径与目标码率 | 平均 CPU 核数 | 进程树写入 MiB/s | 平均 GPU / 编码器利用率 | 整卡显存峰值 MiB | 录像段采集延迟 P95 毫秒 |
| --- | ---: | ---: | --- | ---: | --- |
| JPEG 中转 8/8/8 | 4.39 | 4.29 | 21.4% / 18.9% | 3942 | 29.0 / 33.3 / 33.4 |
| 纹理直通 8/8/8 | 2.00 | 4.23 | 21.6% / 30.9% | 3142 | 21.1 / 22.5 / 22.7 |
| 纹理直通 6/3/3 | 2.00 | 2.96 | 20.6% / 30.8% | 2855 | 20.9 / 22.5 / 22.7 |

资源采样从三路都开始录像后 1 秒到首路结束，显卡数值包含桌面负载。相同码率下，减少 JPEG 中转主要降低 CPU 与采集延迟。旧路径已按需落盘，降低目标码率才明显减少写入。6/3/3 一轮录像共 153.06 MB，四个抓拍点的 12 张原片共 4.74 MB。进程树还写入时间线、索引、日志等。

6/3/3 一轮控制超期为零。下视在录像开始前有一次 214.7 毫秒延迟，录像段最高 42.8 毫秒。8/8/8 直通轮的状态流在落地待机时首次记录到一次控制超期。双廊结果仅覆盖本机这组配置，未验证双厂长航次或 UE。
