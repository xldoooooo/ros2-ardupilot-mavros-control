# 合成厂房与离线建模

`factory` 将[米制场景](../scenes/factory.yaml)中的静态碰撞体建成厂房、货架、托盘、纸箱及设备。模型与材质为本项目程序生成的样例，未使用现场测绘或第三方素材。内含 [厂房 GLB](hall.glb)、[飞机 GLB](aircraft.glb)及[混凝土地坪](slab.jpg)，总计约 4.6 MiB。运行工作台和批处理均无需 Blender。

## 在工作台查看

按[平台说明](../README.md)安装工作台依赖。在仓库根目录运行以下命令。

```bash
.venv/bin/python -m visual_simulation workbench --scene factory
.venv/bin/python -m visual_simulation workbench --scene fuyang
```

- `factory` 打开三维自由视角。左键环绕，右键平移，滚轮缩放，双击复位。剖面隐藏屋顶和近侧墙体、货架，俯视只移除屋顶。跟随从后方看通道，机体视角可绕飞机转动。「标注」控制航线、轨迹、点云和视锥，「包络」显示机身和旋翼的净空评估球。
- 在「航点」表选中行后点「移至此点」，或编辑 FCU 位姿。切换下视、云台检查光轴和遮挡。两个几何相机均隐藏机身、计划、标注和真值轨迹，保留厂房、实物印刷品与动态障碍。记录的下视和云台原始帧从[回放入口](../rendering.md)查看。
- 选二维可量距、拖动物体或编辑表格。比较两次记录时，三维绿色为 A，紫色为 B，显示各自主位姿流的已记录路径。姿态缺测或间隔超过二维地图的阈值时分段。仅在工作台观察层使用这些数据。时间定位、净空跳转和事件检索与二维共用。
- `fuyang` 延续轻量程序化场景。两种场景的航线与地面标记相同。厂房版本采用独立实物外观、左侧伸出的云台、立柱和木箱，不能把两个场景的运行差异全归因于模型面数。

## 草莓工厂的两套参数

[建德](../scenes/strawberry_jiande.yaml)和[富阳](../scenes/strawberry_fuyang.yaml)依据现场图的可见结构生成。用白色栽培槽、分层灯带、青绿色风机、灰蓝地坪、双导轨和带桨罩的机体模拟通道内视野。检出内容只含程序化模型和材质。没有使用现场照片贴图、测绘点云或生产地图。

```bash
.venv/bin/python -m visual_simulation.factory.dynamics --build
.venv/bin/python -m visual_simulation workbench --scene strawberry_jiande
.venv/bin/python -m visual_simulation workbench --scene strawberry_fuyang
.venv/bin/python -m visual_simulation.factory.build --scene strawberry_jiande --output visual_simulation/local/planting
```

当前按两排架的**结构净通道宽度**理解现场给出的 0.90 m 和 1.00 m，层距均为 0.50 m。其余尺寸、灯光、植株分布和安装偏置取合成值。通道宽与架深独立，若现场口径不同，可在副本的「场景 YAML」中分别修改 `world.crop.aisle_width_m` 和 `rack_depth_m`，再导出对应资产。巡检小牌独立设置为 45 mm，随宽度调整时需同步修改 `world.targets` 中的 Y。十点航线、黑线及地面 Tag 不随货架移动。

- `start_x_m` 和 `length_m` 确定两排架覆盖的 X 范围。每排 `bays` 跨，`levels` 层。第一层槽口高度为 `first_lip_m`，之后每层递增 `pitch_m`。默认从 −1 m 到 31 m，每 2 m 一跨，六层。
- [几何生成器](crops.py)按 `seed` 为每排每层每跨独立选取一种植株模块。每段叶片和果实整体向通道内的最大伸出量在 `encroachment_m` 指定区间取五档，默认 12–55 mm，设置 `[0,0]` 可检查完全不外伸的布局。每段存在空隙，碰撞与简化射线使用保守的段包围盒。默认 192 个植株盒，栽培槽、立柱、风机等另计。生成的行在碰撞体表只读。保存 YAML 时仅保留生成参数和手工对象。
- [栽培建模](grow.py)构造曲面三出叶、叶脉、花、果梗、不同成熟度的草莓、供液管路和灯具。相同模块链接同一张网格，glTF 节点平移后与碰撞盒中心重合。Qt 和 EGL 使用表面三角形。叶隙的可见性、亮度和色彩会与盒状简化相机不同。贴图循环使用，不能据此评估真实成熟度、病斑或果量。

编辑时切换到「机体」或「跟随」并点「演示」，即可观察 11 秒的升速、悬停、掠过与停桨，演示仅改变三维视图。打开「气流」查看风速、受力、位移与桨盘下方一倍高斯宽度。红色球体是原净空判据，橙色护栏盒用于辅助检查。设备依赖、录制命令与结果见[动态验收](../realism.md)。详细设计见[植株与材质](botany.md)、[旋翼与相机](aircraft.md)和[气流模型](physics.md)。

## 多廊原生场地

[L1 布局](../layouts/README.md)以每排的西端、中心 Y、跨数和层距定义结构。富阳默认 5 道、每排 30 m，建德默认 5 道、每排 40 m。地坪、封端、导轨、灯具、支架、牌面和植株均由同一份布局生成。新布局的导轨起于西侧架端，起降区与横向联络道单独留空。旧单廊的导轨位置和告警保持原样。

[物理展开](multihall.py)和[架面分配](crops.py)让中间架排由相邻两道共用，每个临廊面逐层布株。每面的株数取架长乘每米株数后取最近整数，恰好居中时取偶数，最少一株。每段最多八株，尾段按实际余数截取完整的冠和器官。[网格装配](prototypes.py)复用已入库的米制模板，一次变换顶点、法向、根、尖和受风面积。布局结构变化会派生独立的 `local/multihall/<hall_hash>/` 缓存。只改路线或印刷退化时复用原生架体。

局部 `rack.crop` 可覆盖全场预设。[生菜、罗勒和番茄幼苗](nursery.py)的叶形、用色及气动参数均为未标定的合成近似。生菜按大叶模态响应，罗勒和番茄幼苗按小叶模态响应。三者均无果实。此处株高、外伸和净空只描述模拟布局。

在仓库根目录执行下列命令导出一份全新的富阳数据。建德替换 `site` 即可。自定义例改 `plan` 并按文件内的 `farm` 选择子目录。烘焙使用项目环境的 embreex 和 scipy。

```bash
p=.venv/bin/python
site=fuyang
plan=visual_simulation/layouts/$site.json
data=visual_simulation/local/native-$(date +%s)
"$p" -m visual_simulation.factory.dynamics --build
"$p" -m visual_simulation.ue.export --layout "$plan" --output "$data"
"$p" -m visual_simulation.ue.bake --folder "$data/$site" --output "$data/$site/static.bin" > "$data/$site/bake.json"
"$p" -m visual_simulation.ue.export --layout "$plan" --output "$data" --verify
```

`--verify` 只读核查数据根。它按布局重读 Qt 与 EGL 共用的 Rig，比较全部网格、全局器官、静态盒、牌面、线段、Tag 黑边四角、缺陷贴图及灯具。JSON 的 `max_delta_m` 按对象给出 ENU 各轴最大绝对偏差。若存在烘焙文件，要求其长度及三份摘要都对应当前导出。未烘焙时 `static_sha256` 为空，启动 UE 科研采集前仍需烘焙。投影和闭环另行核验。

| 原生文件 | 约定 |
| --- | --- |
| `scene.json` | 记录各项摘要、几何版本、架排、层位、朝向、作物与灯组。每个有器官的部件使用从 `begin` 起、长度为 `count` 的连续全局 ID |
| `geometry.bin` | 每个原型一份 14 个 float32 的顶点流及 uint32 三角索引，小端。局部关节号加 `begin` 绑定到全局表 |
| `organs.bin` | ID 从 0 开始。每项 44 字节，小端 `uint32` 类型后跟 10 个 `float32`，依次为 ENU 根、静止尖、单位法向及面积 m²。类型顺序由 `organ_kinds` 给出 |
| `static.bin` | 每个静态实例顶点一字节可见度，植物和机体单独处理。自定义层距按所在架排取值 |

多廊 `mesh_version=2` 保持供液管和纵梁在跨间连续，按排安装对应层数的风机与立柱支件。`mesh_version=3` 将原生顶灯和灯具实体按展示层的各廊位置分布。墙间长度除以 3 米，按正数半值向上取整得到列数，列距为墙间长度除以列数。第一列在西墙内 0.75 个列距，灯列在各廊中心向 +Y 偏 0.15 米。灯具按模板底面调整水平尺寸，保留原生高度。开关灯改变发光材质，保留灯具背板与支件。旧单廊与 6 米样板继续使用原入口。

L1 默认使用版本 3，旧多廊原生清单未写版本时按 1 读取。展开后的记录保留 `world.crop.mesh_version`。复跑旧版时，给 `ue.export --layout` 加 `--mesh-version 1` 或 `--mesh-version 2`，分别在新目录导出并烘焙。每版的 `hall_hash`、网格和烘焙结果须分别核验。核对顶灯时，按[固定机位实测](../ue/landmarks.md)比较相同输入，两次采集应保持标记、植株器官、装配、光心姿态和曝光表不变。

## 修改布局并导出

重新制作单廊模板资产和离线 Cycles 预览需要 Blender。可用系统包管理器安装 `sudo apt install blender`，或者放在 `visual_simulation/local/blender/blender`。脚本先查 PATH，可传 `--blender /path/to/blender`。本机验证过 Blender 4.0.2，离线 OptiX 参考图使用 4.2.9，需启用标准 glTF 2.0 插件。脚本以工厂设置在后台独立运行，不向项目 Python 安装 bpy。

```bash
p=visual_simulation/local/new-hall
.venv/bin/python -m visual_simulation.factory.build --scene factory --output "$p"
# 在工作台修改并保存这个独立副本
.venv/bin/python -m visual_simulation workbench --scene "$p/factory.yaml"
.venv/bin/python -m visual_simulation.factory.build --scene "$p/factory.yaml"
.venv/bin/python -m visual_simulation.factory.build --scene "$p/factory.yaml" --preview "$p/preview.png"
```

`--output` 创建含 YAML 的新目录。省略时会更新配置所指向的 `hall.glb`、`aircraft.glb` 及 `slab.jpg`。工作台单独另存 YAML 会保留原资源引用。建新布局应先按示例导出独立副本。`--preview` 仅读取现有模型，用 Cycles 依次尝试 OptiX、CUDA 与 CPU。光源与 Qt 观察光照独立，支持[指定机位、旋翼快门和植株形变](aircraft.md)。

[建模入口](build.py)读取同一份 YAML，生成[材质图集和地坪](textures.py)，调用 [Blender 建模脚本](blender.py)。脚本为各碰撞体创建一张带名称的网格，按面分配涂装、金属与发光材质。彩色图集嵌入 GLB，纸箱和设备的印刷图案循环使用，条形纹样不承载业务标识。地坪绘入接缝、磨损、警戒线和静态接触阴影。Qt 在此基础上叠加实时环境光遮蔽。货架中的空隙、顶棚管线、灯管、门窗和电机细节仅用于展示。

| 修改目标 | 场景字段与单位 |
| --- | --- |
| 厂房尺寸 | `world.boxes` 中四面 wall 和 ceiling 的 center、size，地坪 `background.bounds` 按 xmin、ymin、xmax、ymax 设置 |
| 货架与通道 | 每排一个 kind 为 rack 的对象，X 为长度，Y 为深度，Z 为高度，bays 和 levels 控制跨数与层数。内侧净宽由两排内边缘的 Y 差确定 |
| 真值目标 | `world.targets` 的 center 与 size，牌面朝 −Y。不会自动挪动航点或校准表 |
| 障碍 | column、obstacle 分别生成立柱和木箱。含 `active_s` 或 `velocity_m_s` 的对象由运行时按记录秒数绘制，生效区间左闭右开，速度为 ENU 米每秒 |
| 机体和相机 | `world.body` 定义净空球，`world.cameras` 定义 FLU 米制偏置和角度制旋转。机体示例以固定机架为基础，改变安装位姿或旋翼尺寸后需重新检查包络 |

[Qt 映射](../render3d.py)将 ENU 米转换成厘米 `(x,z,-y) × 100`。Blender 顶点使用 ENU 并减去 `world.origin`，导出为 Y 轴向上的 glTF 米制坐标。Qt 加回原点平移。机体几何使用 FCU 局部 FLU，草莓场景另挂四个局部桨轴和云台。静态碰撞的主判据使用 YAML 保守包围盒。几何相机可以透过空货位，简化射线和净空判定仍按整排外包体处理。编辑态改动静态几何后，工作台会提示 GLB 签名失效并切回简化外观，地坪上的接触阴影和警戒线至重新生成时才更新。

## 验证

```bash
bash tests/run.sh --tests tests/visual_simulation/test_factory.py tests/visual_simulation/test_render3d.py
QT_ENABLE_HIGHDPI_SCALING=0 QT_SCALE_FACTOR=1 .venv/bin/python -m visual_simulation.factory.capture \
    --output visual_simulation/local/factory-frames
```

第一条无需 Blender 或图形设备，直接解析二进制顶点，核查三个场景所有静态网格的 ENU 范围、飞机顶点与五个净空球的关系及布局失效提示。第二条需图形桌面，读取 Qt 帧缓冲，保存全景、通道、近景、机体、视锥、两相机、轻量对照与 `capture.json`。指定 `--scene strawberry_jiande` 或 `--scene strawberry_fuyang` 并更换输出目录可检查草莓场景，另存通道内跟随和侧视叶丛。导出的模型统计如下，未计运行时叠加的地面和巡检小牌。

| 场景 | 静态节点数 | 共享去重后网格数 | 静态三角形数（展开实例） | 飞机三角形数 |
| --- | ---: | ---: | ---: | ---: |
| factory | 9 | 9 | 37,572 | 2,384 |
| strawberry_jiande | 251 | 35 | 2,937,362 | 23,420 |
| strawberry_fuyang | 251 | 35 | 2,943,278 | 23,420 |

以下数值为二期历史对照。RTX 3080、Qt 6.11.1 实测，三个场景的下视和云台切换观察标注前后，最大通道差值均为 0。下视 1920 × 1200、零残差针孔投影，首点、偏航 +90°、升高至 2.75 m 时，实测 Tag 0 四角最大误差分别为 1.02、0.76、0.91 px。另将通道从 4 m 加宽到 5 m，每排从 14 跨四层改为 12 跨三层，调整木箱、立柱、目标和模型原点至 `[3.4,-0.8,0.2]`，重导出后九个包围盒仍与场景一致。另加沿 +Y 移动的障碍，1 s 出现，3 s 已移动 1.2 m，5 s 消失。这些检查覆盖模型与观察器，不评价闭环吞吐或实机效果。
