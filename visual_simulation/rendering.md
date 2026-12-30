# 三维观察、媒体回放与渲染基线

安装[工作台依赖](README.md#按需安装)后运行以下命令。默认二维，左侧下拉框可切换三维。按「跟随」查看双排货架、机身和视锥，按「自由」旋转和缩放。只读会话默认打开三维，不持有飞行控制权。

```bash
.venv/bin/python -m visual_simulation workbench --scene fuyang --camera refresh
.venv/bin/python -m visual_simulation workbench --record "$record"
```

- 自由视角左键旋转，右键平移，滚轮缩放，双击复位。侧视和自由的「剖面」只隐藏近侧简化货架和墙体。俯视保留完整几何。右侧 OpenCV 下视仍使用记录的镜头效果，三维「下视」「云台」是独立针孔预览。
- 二维地图可拖动碰撞体、巡检目标和 Tag，表格编辑中心及尺寸。独立 GLB、碰撞几何和目标不会互相跟随。工作台首次改动实物 Tag 时保留编辑前的校准表，旧场景也如此。若要同步，切至「校准表」点「按实物更新」。ground_station 会话内禁用工作台编辑和实验启动，选点和预览偏差只改变观察端，冻结期间飞行继续。
- 带 `media/inventory.json` 的巡检回放中，右下的「A · 云台」显示本轮成品。选照片将 A 的主光标定位至该帧曝光时刻，联动下视、轨迹和曲线。切回「跟随录像」或拖动时间轴按 `media/gimbal.jsonl` 的曝光时刻取上一帧，再用精确 PTS 匹配 MP4。下视与云台各自显示帧号及采样时间，间隔过大、帧丢失、文件摘要不符或跨轮票据不匹配时保留缺口与告警。详情显示点号、03、任务票据、曝光和位姿。比较两轮时云台固定为 A。
- [三维适配](render3d.py)使用 ENU 米到 Qt 厘米的变换 `(x,z,-y)×100`。下视物理外参来自 `scene_camera`，光学右下前转为 Qt 右上后，非对称视锥按 K 与像素中心计算。绿、橙线分别标出下视和云台的 1 m 深截面。机体示意色块不参与净空计算。可选 `world.asset` 是 Y 向上、米制的本地 GLB，`world.origin` 是其原点在 ENU 中的位置。缺失或加载失败显示简化几何。GLB 成功加载时替代简化建筑。Qt Quick 3D 不可用时保留二维。
- [工作台](workbench/window.py)只将记录或草稿传给 [World.qml](workbench/World.qml)。回放按 A 的姿态流更新，EKF、raw、extnav 和参考使用图例色彩，详细轨迹和误差放大留在二维。三维针孔预览不参与生产检测或媒体交付。原片和录像按[云台回放](workbench/gimbal.py)读取。

## 避障回放

场景 `aisle` 可选直线、模拟 CHECK_LINE、原生遇障悬停或自主避障。原生选项依赖带原生规划器的隔离构建，要求设置 `world.lidar` 并关闭校准。在编辑器「碰撞体」中填写 `active_s`，例如 `[21,25]` 表示第 21 秒起显示，到第 25 秒撤走。编辑态保留所有对象，运行和回放按记录时刻显示。

[规划图层](workbench/planning.py)读取同一记录中的 `scans` 和 `plans`，只在已标记 map 恒等变换的仿真记录上叠加。青色是按估计位姿配准的点云，洋红色是最新原生规划输出，各段按自己的秒数计算三次多项式，不表示控制器已经采纳。红色半透明球表示 FCU 和旋翼包络。点击「最小净空」跳至评价器记录的最近接时刻。光标数据沿用前一有效采样，扫掠计算以独立指标为准。

## 复跑

目录须尚未创建。桌面用实际 Qt DPR 验证逻辑像素到物理像素的转换。末条为独立的无显示验证，纯色、静帧、无硬件后端或尺寸不符会写入 `benchmark.json` 并返回非零。

```bash
d=visual_simulation/local/render
for scale in 1 2; do
    QT_ENABLE_HIGHDPI_SCALING=0 QT_SCALE_FACTOR=$scale .venv/bin/python \
        -m visual_simulation.render_bench --frames 240 --output "$d/dpr$scale"
done
env -u DISPLAY -u WAYLAND_DISPLAY QT_QPA_PLATFORM=offscreen .venv/bin/python \
    -m visual_simulation.render_bench --frames 240 --output "$d/offscreen"
```

## 本机实测

开发机 i5-12600KF，约 32 GB RAM，RTX 3080 10 GB，NVIDIA 580.178.04，Qt 6.11.1，X11 / OpenGL 4.6。场景 `fuyang`，合成货架和可见目标，无外部模型。固定路径平移 0.35 m，无随机项。每档预热 6 组再取 240 组。Qt 在一个 GUI 线程内顺序更新同姿态各视图，包含同步帧缓冲读回。传感器各自转为 BGR 并以质量 95 编码 JPEG，不含落盘和检测。主视图包含 MSAA 与读回，无编码。三路窗口资源均驻留。

两个 DPR 下主视图均为 1280×720、下视 1920×1200、云台 1920×1080，物体随姿态变化。真值 `(-0.10,0,1.25)`、同位置偏航 +90°、升至 2.75 m 三个姿态，在三维下视读回中均检出 Tag 0。与零残差 OpenCV 针孔投影逐角比较，4 个角的最大偏差依次为 1.02、0.76、0.91 px，包含角点检测及栅格量化误差。不能外推到畸变原片或实机标定。

| DPR | 刷新负载 | 组/s | 总耗时中位/P95/最大 ms | CPU % | 峰值 RSS MiB | GPU % | 显存 MiB |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 主视图 | 200.0 | 4.4/7.9/14.5 | 87 | 574 | 12 | 2237 |
| 1 | 下视 | 60.8 | 15.1/24.3/34.1 | 99 | 575 | 20 | 2238 |
| 1 | 云台 | 74.2 | 12.5/18.5/24.0 | 111 | 575 | 23 | 2239 |
| 1 | 双相机 | 30.4 | 31.5/43.5/104.2 | 98 | 576 | 18 | 2237 |
| 1 | 主视图与双相机 | 30.2 | 31.5/44.7/52.0 | 104 | 578 | 18 | 1876 |
| 2 | 主视图 | 428.0 | 2.3/2.7/4.2 | 102 | 559 | 2 | 1920 |
| 2 | 下视 | 121.7 | 8.0/10.0/14.5 | 144 | 560 | 18 | 1920 |
| 2 | 云台 | 120.3 | 8.2/9.6/13.5 | 138 | 560 | 52 | 1900 |
| 2 | 双相机 | 61.6 | 16.0/18.8/24.1 | 141 | 561 | 32 | 1907 |
| 2 | 主视图与双相机 | 55.7 | 17.3/21.6/25.2 | 137 | 564 | 25 | 1907 |

双相机负载分项如下，单位 ms，依次为中位/P95/最大。Qt 的 `grabFramebuffer` 包含渲染和同步读回，无法从这个调用拆出纯 GPU 耗时。

| DPR | 相机 | 渲染及读回 | BGR 转换 | JPEG 编码 |
| --- | --- | --- | --- | --- |
| 1 | 下视 | 6.64/11.49/71.50 | 1.43/2.84/5.17 | 6.29/11.51/13.68 |
| 1 | 云台 | 6.27/10.49/21.19 | 1.33/2.36/3.93 | 5.89/10.70/31.87 |
| 2 | 下视 | 3.63/4.89/8.72 | 0.43/0.57/0.73 | 3.85/4.53/8.87 |
| 2 | 云台 | 3.31/4.66/6.85 | 0.37/0.46/1.64 | 3.67/4.27/6.38 |

CPU 为进程 CPU 时间/墙钟，一核 100%。RSS 为进程累计峰值。GPU 为 nvidia-smi 每 150 ms 采样的整卡利用率中位数，显存取整卡采样峰值。宿主机同时用于其他工作，负载未固定。此前同场景两档双路分别为 49.3、51.4 组/s，差异不能归因于缩放。主视图数据是无垂直同步限制的读回吞吐，不代表实际交互刷新率。未在该进程内接入 SITL、控制、媒体流水线、点云或实机，单次平均高于 60 组/s 仍不证明稳定双路 60 FPS。DPR 1 的双路 P95 已超过 30 FPS 单帧预算。

## 选型

桌面三维观察可继续采用 Qt Quick 3D。关闭显示环境变量后，Qt offscreen 没有 RHI 设备，三路返回指定尺寸的纯色帧，移动前后变化量均为零。此配置的无显示三维未通过。无显示批处理可用默认 OpenCV 下视和独立合成云台，或采用以下经过单独验收的 EGL 路径。

## 工厂三维与无显示 EGL

草莓场景的动态路径见[三维实测](realism.md)。默认 `world.quality: realtime`，两端读取 GLB 的第二套 UV、程序图集和相同的器官位移表。Qt 使用自定义材质，EGL 使用分层局部阴影和近似高光。工业场景与 `world.quality: light` 保留静态路径。选择 OpenCV 后使用简化盒体。以下二期测量保留原始版本及口径。

[建模和布局](factory/README.md)说明桌面交互、视锥、包络、观察层隐藏与 GLB 生成。三种画面来源须分开使用。

- Blender 仅离线建模和输出 Cycles 预览。工作台以 Qt Quick 3D 显示 GLB、照明、环境光遮蔽和观察标注。工作台的二维预览使用几何投影。
- [EGL 相机](egl/__init__.py)在隔离进程内向当前线程持有的本地 pbuffer 绘制 GLB 三角形、图集、地坪、标记、巡检小牌和移动盒体。[设备模块](egl/device.cpp)以深度缓冲决定遮挡，模板缓冲检查实际最前方的牌面，读回 BGR。没有 Qt 的观察标注、机体、实时环境光遮蔽和完整 PBR 光照。下视与云台的位姿都来自对应曝光时刻的真值，生产算法只接收传感器数据。碰撞和简化射线仍用保守盒。
- EGL 模式需要工厂资产、已校正的针孔镜头和零残差。工作台的「实验设置」勾选 EGL 可选此组合。默认 OpenCV 路径保留镜头畸变、标定误差等实验，独立于 GPU。显式指定 EGL 后若能力缺失会中止该例，避免混用两种成像结果。

按[可选依赖](README.md#按需安装)准备头文件、编译器及 EGL 驱动。只需在开发机单独构建该模块，产物放在忽略的 `visual_simulation/local/egl`，不进入 ROS overlay。

```bash
bash visual_simulation/egl/build.sh
d=visual_simulation/local/bench-$(date +%s)
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation.egl --scene factory --count 360 --output "$d/egl"
for scale in 1 2; do
    QT_ENABLE_HIGHDPI_SCALING=0 QT_SCALE_FACTOR=$scale .venv/bin/python -m visual_simulation.render_bench --scene factory --frames 60 --output "$d/qt-$scale"
done
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation.render_bench --scene factory --frames 15 --output "$d/check-qt-offscreen"
```

最后一条用于单独排查 Qt 纯色帧，本机返回失败。EGL 验收检查实际设备、两路尺寸、动态范围、移动后像素变化和三个姿态的 AprilTag ID 与角点对应。读回计时含同步等待。成对吞吐包含两次独立 JPEG 编码，不含飞行。完整飞行和时延分布另见[本轮验收](phase2-results.md)。

### 固定姿态的遮挡、射线和配准对照

```bash
d=visual_simulation/local/alignment-$(date +%s)
for scene in factory strawberry_jiande strawberry_fuyang; do
    env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation.egl \
        --scene "$scene" --count 3 --alignment --output "$d/$scene"
done
```

布局变更后传入导出的 YAML 路径。每次会写入 `bench.json`、原始相机画面、24 cm 挡板对照 `alignment-1..3.png` 和较窄挡板 `partial-1..3.png`。这三对短采样只用于核对几何。两个挡板独立沿 X 平移，首个时刻位于视线侧边，第二个时刻穿过镜头至首块目标牌中心的射线，第三个时刻移除。要求深度测试读到的目标 ID 依次为可见、遮挡、可见，核对实际像素变化和移除后射线恢复。近距离全遮挡可能恰好为单色，单色帧不用于证明渲染可用。局部遮挡必须仍有画面内容。

同姿态将一束验证射线的原点放到云台光心，独立计算挡板迎光面的交点，再将定位估计沿 X 偏移 +0.12 m。点云配准应随之平移，视觉几何和机体净空不动。此处使用专用探针，正常规划仍使用 `world.lidar` 的安装和视场。包围盒射线覆盖结构和叶丛，巡检印刷品不参与测距。目标牌中心可见性由实际渲染的图元和深度决定。
