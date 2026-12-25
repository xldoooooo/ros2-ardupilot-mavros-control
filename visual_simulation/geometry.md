# 平面场景、投影与几何真值

[scene.py](scene.py) 解析场景并生成米制路径，[ground.py](ground.py) 把同一组图层投到地图或针孔像面，[camera.py](camera.py) 处理镜头、图像效果和标注。核心只需 Python、NumPy、PyYAML 及含 ArUco 的 OpenCV。下面的命令在仓库根目录运行，无需启动 ROS、SITL 或显示服务。

## 先生成同底图对照

```bash
.venv/bin/python - <<'PY'
from pathlib import Path
import cv2
from visual_simulation.scene import load_scene, save_scene, generate_lines
from visual_simulation.camera import Renderer, load_camera

out = Path("visual_simulation/local/variants")
scene = load_scene("broken")
for name, lines in [("empty", []), ("continuous", [0, 13]), ("three", scene["lines"])]:
    save_scene(dict(scene, lines=lines), out / f"{name}.yaml")

for seed in (42, 43, 44):
    cfg = {"coverage": 0.5, "length_range": [0.2, 1.7], "gap_range": [0.08, 1], "seed": seed}
    variant = dict(scene, lines=generate_lines(scene, **cfg), line_generation=cfg)
    save_scene(variant, out / f"seed-{seed}.yaml")

lens = load_camera("standard")
pose = [0.8, 0, 1.5, 0, 0, 0]
renderer = Renderer(out / "three.yaml", lens)
assert cv2.imwrite(str(out / "camera.png"), renderer.render(pose))
assert cv2.imwrite(str(out / "map.png"), renderer.map_image([-0.5,-1,13.5,1], 1400, 200))
print(renderer.annotations(pose)["lines"])
PY
```

[broken.yaml](scenes/broken.yaml) 只铺设 0.4–1.2、4.0–4.15、7.2–11.6 m 三段。[standard](scenes/standard.yaml) 和 [tags](scenes/tags.yaml) 用 0、3、6 m 三站往返对比断线与无黑线。[mixed](scenes/mixed.yaml) 用 0、5.06、13.22 m 三站，含轻弯、局部遮挡和末段缺线。以上均为合成几何。用真实纹理前按[现场重建说明](field/README.md)生成本地素材。

## 场景格式 v1

YAML 和 JSON 均可。长度为米，角度字段以 `_deg` 标识。世界系 X 向东、Y 向北、Z 向上，正航向从 +X 转向 +Y。俯视图右方是 +X，上方是 +Y。地面默认 `ground_z: 0`，航点 Z 是世界高度。航点、线、Tag、遮挡均允许空列表。

| 字段 | 含义 |
| --- | --- |
| `waypoints` | 每项给 x、y、z、yaw_deg，可加 tag_id、continue_window。示例用 FIRST → NEXT → NEXT → FIRST → NEXT 演示开窗与重开 |
| `segments` | 可选航点索引对，编号从 0 起，缺省按相邻航点连线。供地图与沿程黑线定位，飞行顺序由 waypoints 决定 |
| `lines` | 下表三种定义可混用，默认宽 0.015 m。正 offset 向行进方向左侧偏移，正 bend 令中点再向左弯，单位均为米 |
| `tags` | 场景中真实布置。给 id、x、y、size，z 缺省为地面，yaw_deg 缺省为 0。size 量编码最外黑边，不含纸张。occlusion 从纸张右边遮盖指定比例，0 到 1 |
| `configured_tags` | 可选的独立校准表。批处理省略时按该次输入的初始实物布置生成。要测试错位，明确写出独立坐标。工作台首次移动、增删实物会保留改动前的表 |
| `occluders` | `points` 是世界 XY 多边形，覆盖线和 Tag，`color` 为 BGR 三通道颜色 |
| `background` | `color` 设纯底色及图外填色。可选 `texture` 加 `bounds: [xmin,ymin,xmax,ymax]`，以外边界定位，第一像素中心在左上角内侧半像素 |

```yaml
lines:
  - {start: [0.25, 0.1], end: [0.85, 0.2], width: 0.02}
  - {segment: [0, 1], start: 2.8, end: 4.3, offset: -0.06, bend: 0.01}
  - {points: [[4.5, 0.1], [4.6, 0.08], [4.9, 0.12]]}
```

`segment` 可为单个编号或连续有向航段编号列表。起止距离从首段的起点算水平弧长，允许倒序。可用 `[0.4,1.2]` 简写第 0 段上的区间。使用 `generate_lines` 时，覆盖率是所选航段上累计线长与段长之比。长度和内部间隔都受给定范围约束，两端留白自由分配。若三者无可行解会明确报错。保存实际几何，即使不再运行随机生成器也能复算。

Tag 的 +X 朝官方纸样上方、+Y 朝左，角点按官方左上、右上、右下、左下顺序排列，对应 OpenCV 的 2、3、0、1。标准图案支持 tag36h11、tag36h10、tag25h9、tag16h5，生产校准用 tag36h11。实拍 `texture` 应为官方朝上的正方形正射图，黑边到图边的单侧留白用 `border_cells` 指定。无留白时自动补一格。建议填写 `texture_id` 和 `texture_family`，改变身份后自动改用对应的标准图案。若省略这两个字段，用户自行保证纹理内容与 ID、家族一致。

纹理路径相对场景文件，加载转为绝对路径，另存时重算相对路径。`field-original` 的 `baked` 底图已包含标签与黑线，`baked_geometry` 保存原布局签名。修改标签或线后自动选择 `editable_texture` 干净底图，重新绘制剩余图层。自行制作同类场景时先准备两张底图，再将 `geometry_signature(scene)` 写入该字段。

## 相机与标注

`Renderer(scene, camera)` 按传入的相机模型投影。直接传 `load_camera("refresh")` 可得到原始镜头图像，实验入口经 `image_camera(lens, video)` 选择实际输出网格。给 `render` 和 `annotations` 的位姿是 FCU 中心的 `[x,y,z,roll,pitch,yaw]`，单位 m、rad。取 `R=Rz(yaw) Ry(pitch) Rx(roll)`。相机光学轴为右、下、前，FCU 轴为前、左、上。安装矩阵 `T_fcu_camera` 由光学系变到 FCU。光心为 `p + R t_FC`，光学系到世界旋转为 `R R_FC`，杆臂仅作用一次。世界点经逆变换、透视除法及 OpenCV 径向和切向畸变落到输出像素。渲染先画含边缘余量的针孔图，再按输出像素反查针孔像面，避免桶形畸变黑角。

[standard](cameras/standard.yaml) 为 640×480、焦距 640 px、无畸变且与 FCU 共中心的理想镜头。[refresh](cameras/refresh.yaml) 复制开发机留存的翻新机 UQ212 小视场参数，档案含源文件 SHA-256。标定来自 `uq212_narrow_runs/20261102-171744-403936`，1920×1200，重投影 RMS 0.8135 px，10、15、18 号样本待复核。前 107 mm、下 15 mm 为机械估值。第三架也使用 uav002 名称，镜头不同。

实验默认 `video.rectify: true`，保持 K、分辨率和安装矩阵不变，按去畸变后的网格直接成像。相对原始桶形畸变图，边缘视野会缩小。图像、地面视场、角点和线段标注共用同一网格。算法侧使用所选档案的 K、安装矩阵和全零 D，避免重复校正。关闭去畸变时各自使用原始 D。

`video.residual_px` 默认 0.25 px。将理想画面四角通过物理镜头投影，计算四个像素位移中的最大长度 M。以 `min(1, residual_px / M)` 等比例缩小整个位移场。八参数模型保留径向分母并对分子差值缩放。设为 0 或原本无畸变时使用针孔模型。该量是可控的系统残差，与标定重投影 RMS 含义不同。模型没有模拟真实去畸变时的裁切策略、两次插值和插值噪声。

切换镜头可复制 YAML 后调整 `width`、`height`、内参 `K`、畸变 `D` 及刚体变换。D 顺序为 k1、k2、p1、p2、可选 k3 和可选 k4 至 k6。使用同分辨率的另一档案作为实验 `calibration`，即可单独改变被测算法的标定。镜头改动后请更新档案名与来源。任一有效视场内应保证畸变模型可逆。

`video.effects` 中 `brightness` 为乘数，`noise_std` 为各 BGR 通道独立加性高斯噪声的 8 位灰度标准差，按四条固定行带独立设种子。`blur_px` 为直线核长度，`blur_deg` 从图像右侧顺时针量取。`jpeg_quality` 取 1 至 100。省略或给 0 时预览与离线样例保留无损画面，实飞轨迹回放和闭环 MJPEG 输入默认按 95 编码一次。模糊核不模拟逐行曝光，光照、噪声及压缩均为人为设定，固定种子只保证同版本模型复现。

`annotations` 保留地面视场、视场内 Tag 角点和轴端，以及扣除纸张和遮挡后的有向线中心段和输出像素。遮挡率以编码面 256×256 网格计算，完全挡住的 Tag 仍保留真值并标记 `visible=false`。局部出框时 `in_frame=false`，`corners` 和 `axes` 为空，`visible_corners` 只列实际入框且未遮挡的角点，保留其官方顺序编号和像素。旧记录不含此字段时，缺失的角点不可推断。

畸变视场每边采 32 条边界射线。接近地平线时显示视场的光轴深度裁至 1000 m 并标记 `footprint_clipped`。光心低于地面或全部向上时真值标为无效。平面模型不重建墙面、深度遮挡和真实反射。小于单像素的线可能仅表现为灰度变化，也可能因采样消失。真值里的几何可见只表示中心段未受遮挡，不能据此推断识别成功。

## 自检与本机采样

```bash
bash tests/run.sh --tests tests/visual_simulation/test_scene.py tests/visual_simulation/test_camera.py
bash tests/run.sh --tests tests/visual_simulation/test_camera_native.py -- -s
```

第二条需要已有 correction_native 构建产物。2026-12-21 开发机，OpenCV 4.6 单线程、refresh 镜头、标准几何，固定种子 23，100 个姿态。每帧仅向 raw Y 加 0.20 m，独立对照期望修正为 −0.20 m。原始镜头模式全部识别，完全遮挡的负例无检测。默认去畸变模式下，同组有一张只剩三个角在画内，检测器未给出位姿。其余 99 张完整可见并通过原生检测和位姿检查。以下为原始镜头预热后同轮结果，耗时随机器负载变化，不作为硬门限。

| 量 | P50 | P95 | 最大值 |
| --- | ---: | ---: | ---: |
| 渲染及 JPEG 编码 ms | 19.41 | 22.22 | 28.18 |
| 生成几何标注 ms | 0.89 | 0.92 | 1.61 |
| 生产检测含解码 ms | 6.18 | 12.95 | 17.90 |
| 每帧最大角点差 px | 0.175 | 0.209 | 0.242 |
| 单帧重投影 RMS px | 0.032 | 0.081 | 0.163 |
| 完整变换平移残差 mm | 0.128 | 0.274 | 0.327 |
| 航向残差 ° | 0.017 | 0.039 | 0.048 |
| 单帧逆算 FCU 水平误差 mm | 4.29 | 21.69 | 41.31 |

近正视平面时 IPPE 的倾角不确定，单帧直接逆算 FCU 可有厘米级偏差。完整变换另外使用同拍的 raw 姿态及高度，两个量应分别解读。该采样不包含飞控融合、物理运动或现场标定误差，实际闭环精度需另查运行记录。

另用 [stress](experiments/stress.yaml) 的亮度、噪声、模糊与 JPEG 质量在 Tag 0 正上方采 30 帧，预热后渲染含编码的 P95 为 standard 45.6 ms、field 75.9 ms、field-original 67.1 ms。仅该复查需要本地现场素材。

```bash
.venv/bin/python - <<'PY'
from time import perf_counter
import cv2
import numpy as np
from visual_simulation.camera import Renderer
from visual_simulation.experiment import load_experiment

cv2.setNumThreads(1)
pose = [0, 0, 1.5, 0, 0, 0]
effects = load_experiment("stress")["video"]["effects"]
for scene in ["standard", "field", "field-original"]:
    camera = Renderer(scene, "refresh")
    camera.jpeg(pose)
    times = []
    for seed in range(30):
        start = perf_counter()
        camera.jpeg(pose, effects=effects, seed=seed)
        times.append(1000 * (perf_counter() - start))
    print(scene, "P95 ms", np.percentile(times, 95))
PY
```
