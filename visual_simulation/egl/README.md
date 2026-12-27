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
