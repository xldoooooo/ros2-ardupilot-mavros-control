# 机体结构与 Cycles 参考渲染

[机体脚本](aircraft.py)只用于带 `world.crop` 的工厂。两种场地共用机体及安装定义。方形双层护栏、四角圆弧、交叉上拱、碳纤维臂、红色电机座、三叶桨、前部 Odin、通风计算机罩、机腹电池和黄色接头按现场影像中可见结构重建。内部电控板、减振件、线束走向、镜头外壳、桨叶剖面及全部部件尺寸为合成假设。未用实拍贴图或外部模型。

## 局部轴与遮挡

- FCU 为 `airframe` 原点，FLU 米制，机头沿 +X。GLB 只保存平移，渲染端在 FCU 下附着四个独立旋翼和云台。桨叶由不同弦长、后掠、扭角和弯度的截面构成，前缘沿旋转方向抬高。每个桨盘的零相位以第一片桨的径向基准沿 +X 定义。电机钟罩、轴帽按轴对称外壳处理，保留在不透明机架网格中，避免高转速曝光积分时消失。
- [桨轴参数](propeller.py)的 `MOTORS` 按 ArduPilot Quad X 的输出编号排列。从上往下看，1 右前、2 左后逆时针，3 左前、4 右后顺时针。对照本机 ArduPilot `5390960a` 的 `libraries/AP_Motors/AP_MotorsMatrix.cpp` 中 `setup_quad_matrix` 和 `libraries/SITL/SIM_Frame.cpp` 的 `quad_x_motors`。若记录来自 `--model +`，相同编号对应右、左、前、后。此时按输出序号转接到 X 形几何，不能当成同机架的逐桨位置实测。
- 现有场景给出四轴中心 XY 分量绝对值 0.16 m 和半径 0.14 m 的净空球。旋翼平面 Z 为 0.027 m。实际合成桨尖中心线的扫掠半径约 0.13034 m，按 `hypot(TIP[0] * rotor_radius_m, TIP[2])` 计算。圆弧与四个球心同轴。连接圆弧的直杆超出五球覆盖范围，[guard_rails](propeller.py)另给四个机体局部包围盒，包含上下横杆与连接套。更改轴距或桨径后须重新导出并检查桨盘与机壳间隙。
- 下视和云台沿用 YAML 的 `offset` 和 `rpy_deg`，云台绕光心作有限的双轴稳定。照片中云台接近机顶，合成外参仍在左侧。观察模型可见壳体和保护罩，虚拟相机按平台契约隐藏本机，无法据此验证实体护栏是否遮挡光路。

## 离线参考

[预览脚本](preview.py)由[生成器](build.py)启动，读取现有 GLB、地坪、印刷品和巡检牌。环境变量只作用于本次 Blender 子进程。以下命令从仓库根目录运行。

```bash
d=visual_simulation/local/cycles
VISUAL_SIM_VIEW=aircraft VISUAL_SIM_SAMPLES=64 .venv/bin/python -m visual_simulation.factory.build \
    --scene strawberry_fuyang --preview "$d/aircraft.png"
VISUAL_SIM_VIEW=berries VISUAL_SIM_RESOLUTION=1920x1080 .venv/bin/python -m visual_simulation.factory.build \
    --scene strawberry_jiande --preview "$d/berries.png"
```

| 变量 | 默认值与单位 |
| --- | --- |
| `VISUAL_SIM_VIEW` | 默认 `aisle`，另有 `hall`、`aircraft`、`motor`、`rack`、`berries`。后两者需栽培架。微距机位按固定种子的果实锚点对焦。 |
| `VISUAL_SIM_POSE` | 默认首航点，JSON `[x,y,z,roll,pitch,yaw]`，ENU 米与弧度。 |
| `VISUAL_SIM_CAMERA` | 可选观察机位覆盖，JSON `[[x,y,z],[目标x,目标y,目标z],焦距mm]`，世界 ENU 米。 |
| `VISUAL_SIM_MOTORS` | 默认停桨，输入同一时刻记录的 JSON，含四项 `phase_rad` 和四项 `rpm`。相位带旋向，转速取非负值。 |
| `VISUAL_SIM_SHUTTER_S` | 默认 1/240 s，以记录时刻居中，在曝光窗口按各轴当前转速匀速采样。设 0 显示瞬时相位。其余物体保持瞬时姿态。 |
| `VISUAL_SIM_STATE` | 可选，同一帧的植株 NPZ 快照，见下文。 |
| `VISUAL_SIM_DEVICE` | `AUTO` 依次选择 OptiX、CUDA、CPU。也可指定 `OPTIX`、`CUDA` 或 `CPU`。GPU 不可用时打印回退提示，日志记录实际后端。 |
| `VISUAL_SIM_SAMPLES`、`VISUAL_SIM_RESOLUTION`、`VISUAL_SIM_EXPOSURE` | 默认最多 48 样本、1920x1080、曝光补偿 0 EV。 |

快照以 `wind_<GLB节点名>` 为键，值为该段按 `mesh.extras.organs` 排列的 float32 数组，每行为 ENU 位移三分量和扭转弧度。只需保存有形变的段。Blender 按第二 UV 通道读出器官序号和权重，反转纹理 V 后复用[实时绑定公式](rig.py)。按需将实例网格独立复制，未受风的植株继续共享原型。可额外用节点名作键，提供按 GLB 各图元 POSITION 顺序拼接的世界 ENU 顶点进行交叉核对。需使用同一布局、种子及 GLB，避免锚点错配。

每跨三列面积光近似分层 LED，顶部条灯提供偏冷的走廊照明。功率与色温取合成值。面光源提供主要照明，灯罩仅对相机和反射光线增强发光，避免整排重复计入能量。采用 AgX 中高对比度和 [Cycles 光源树](https://docs.blender.org/manual/en/4.2/render/cycles/render_settings/sampling.html)。

[叶片漫透射](https://docs.blender.org/manual/en/4.3/render/shader_nodes/shader/translucent.html)、果面微涂层、从图集明度近似的凹凸和地坪粗糙度变化由导入后节点补充，未写回 GLB。机体 [0.55 mm 着色倒角](https://docs.blender.org/manual/en/4.1/render/shader_nodes/input/bevel.html)只改变边缘高光，保留原网格净空。表面反射、接触阴影和间接光按当前姿态追踪。Cycles 参考画面单独计时，[GPU 后端](https://docs.blender.org/manual/en/4.2/render/cycles/gpu_rendering.html)取决于 Blender 构建和设备支持，参考画面不作为工作台吞吐或算法原片。
