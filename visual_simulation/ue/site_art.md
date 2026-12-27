# 两厂共用的展示部件

[site_art.py](site_art.py) 生成可在 UE 运行时拼装的部件库。完整布局由场地文件给出，库中只存局部坐标、材质引用、关节和灯具位置。相同资产可供不同廊数、架长及层高的方案复用。独立包加载已生成的文件，运行时无需 Python。

## 导出与验证

在仓库根目录使用[美术环境](requirements-art.txt)。可在已备妥样板的同一数据根新建 `site`。命令拒绝覆盖既有 `site`，重导请换新批次。

```powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$data = "F:\UE\Benchmarks\Task9\Art-$(Get-Date -Format yyyyMMdd-HHmmss)\data"
& $py -B -m visual_simulation.ue.site_art --output $data
Get-FileHash "$data\site\*" -Algorithm SHA256
& $py -B -m pytest -q -p no:cacheprovider tests/visual_simulation/test_ue_site_art.py tests/visual_simulation/test_ue_crops.py tests/visual_simulation/test_ue_industrial.py tests/visual_simulation/test_ue_interior.py tests/visual_simulation/test_ue_presentation.py
```

`site/scene.json` 的 `schema_version=1`、`library=site-art-v1` 标识部件库版本。`parts` 按 `name` 检索，首档索引在 `mesh`，其余从近到远在 `lods`。`geometry.bin` 复用 [Rig 布局](export.py)，每个顶点为 14 个小端 float，紧接小端 uint32 三角形索引。地坪使用同目录的 `slab-fine.png`、`slab-relief.png`。结构和作物复用 [prepare-art.ps1](prepare-art.ps1) 的 `-Site sample` 生成的 `fuyang/hall-fine.png` 和 `fuyang/hall-relief.png`。材质来源见[扫描清单](scans/README.md)。

## 装配基准

下表为合成展示尺寸，单位为米。灯管尺寸沿用富阳视频估计值，其余未测量尺寸用于展示。现场标记和导航线由独立的布局数据驱动。[MakeFarmSitePlan](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmSitePlan.cpp) 读取校验后的场地，在生成实例时把 ENU 米转换成 UE 厘米。渲染侧对局部顶点也只做一次相同的单位与坐标转换。

| 部件名 | 原点与使用方式 |
| --- | --- |
| `deck`、`cap`、`end`、`fan` | [架排](site_racks.py) 的共享件。标准跨长 2、深 0.70。每层的底板以槽唇为高程，板底 −0.1245。顶部盖板放在最高一层再加一个层距，底面 −0.045。端盖向 +X 入架，风机在西端向 −X 延伸 0.28 |
| `post`、`cleat`、`foot` | 沿廊的可见面以廊边为 Y 原点，+Y 指向架内，对面绕 Z 旋转 180°。立柱高 3.20，起点为地面，每条跨缝放一次。其他高度可组合 `post05` 与 `post01`，保持冲孔间距 0.05。支托逐层对准槽唇 |
| `bed`、`tray` | 草莓槽每跨四格，土面 −0.006。生菜及番茄苗用穴盘底座，承托面 −0.055。槽牌、土壤和滴灌分别有无后缀、`-1`、`-2` 三种组合 |
| `irrigation`、`riser` | 可选的主管和八个滴头，与槽唇同高程基准。竖管从柱脚延伸至最高供水主管，主管位于槽唇下 0.089 |
| `lamp`、`power` | 灯具和可选线束以正上方板底为原点。三根圆管直径 0.026，标准中心距 0.120，灯罩下沿 −0.046。根据 `fixtures` 中的相对尺寸和位置分配光源与回路，`outer` 表示靠廊的一根 |
| `wall`、`door`、`roof`、`ceiling` | [围护](site_room.py) 墙片长 2，面向 −Y。双门组件宽 3.4，面向 +X，替换对应墙片。顶板宽 1.7、长 2，风口、送风管及工作灯每 3 米一组，挂在顶板下 |
| `rail`、`return` | 双轨各宽 0.045、高 0.035，距廊中心各 0.19。每个回弯占用 0.09 的衔接长度，+X 朝廊内 |

当库含 `lamp-45` 时启用窄架灯具及单株变体，旧库沿用原有装配方式。架深 ≥0.69 用标准灯组，0.55 至 0.69 用 `lamp-55`，两者间距均为 0.120。更浅的支架放不下同样的夹具，0.50 至 0.55 用 `lamp-50`，0.45 至 0.50 用 `lamp-45`，间距分别为 0.1075 和 0.095，线束使用相同后缀。区间下界包含在内，上界不含。深度超过 0.70 的余量留在架中部，避免滴灌管与立柱分离。

每一排的底板、顶板、立柱、端盖和风机只放一次。面向通廊的种植槽、线束与灯组按相邻走廊各装一套。`FFarmSiteInstance` 中的 `Aisle`、`Rack`、`Level`、`Bay` 及跨内的 `Patch` 均从 0 计数，`bNorth` 表示位于通廊北侧的架面。南侧架面绕竖轴转半圈，局部 X 指向西方。灯与作物的位置由每件的 `Placement` 变换，单株排序应以变换后的位置为准。

地坪止于厂房的内侧边界。双门组件自带门槛底板，覆盖门扇下方 107 毫米和两侧踢脚处 55 毫米的凹进部分。墙片两端用 22 毫米折边与相邻墙片收口。改动墙体截面后，用 [test_ue_site_art.py](../../tests/visual_simulation/test_ue_site_art.py) 中的覆盖检查确认门槛和墙角没有透空。

## 作物与地坪

[作物](crops.py) 的名字为 `crop-物种-茂盛档-变体`，例如 `crop-strawberry-1-2`。每 0.5 米一簇，原点是槽唇的廊边中点，变体为 0 至 5。草莓偶数变体 2 株，奇数变体 3 株，交替放置形成每米 5 株。生菜和番茄苗均为每米 4 株的参考示例。三种茂盛档用相同变体的固定关节顺序，按稳定的种子和分簇位置在相邻档间选取。分簇内的 `joints` 和 `flowers` 供展示动画定位，详见[作物说明](crops.md)。科研回放另核对物理绑定、布局与版本。

新库用 `strawberry_leaf_poses=2` 声明半米草莓簇有两套叶姿。每档、每个原变体各追加一个 `-leaf` 件，例如 `crop-strawberry-1-2-leaf`。两套叶姿均含四级网格，根、花果和关节表相同。装配时保留原变体选取顺序，独立按场地种子、架号、朝向、层和簇位置选叶姿。检查前 20 簇中的相同叶姿和相邻两簇组合，再向前 20 簇按一半权重检查相邻组合。历史跨过架排的跨缝，换层或换面时重新计算。视角、帧号、茂盛度和网格级别均不改变叶姿选择。

旧库没有该声明和附加件，继续使用原模型。新库在装配前核对 18 对模型的四级网格范围和锚点，缺件或绑定不符会报错。更新时整套重新导出，保留原 `site` 目录作对照。光照缓存键包含 `scene.json` 和 `geometry.bin`，换库后首次加载会重新核对缓存。

自定义密度和无法整簇平铺的短跨用 0.25 米长的单株变体 6 至 8。每面每层先根据整排长度和每米株数计算目标株数，四舍五入后至少保留 1 株，再分配到各跨。草莓靠立柱预留约 0.108 米，密植时跨内实际间距相应调整。相邻跨、上下层的第一簇避开相同变体。展示层的 `FirstPlant` 与 `PlantCount` 只描述该面该层从西向东累计的株序和簇内株数。

地坪从西南角沿 +X、+Y 平铺，每片 2.8 × 1.7，东、北余量单独缩短。地坪顶面比标志平面低 0.0003。两地色板来自原 `slab.jpg` 边缘，粗糙度与起伏来自原环氧地坪扫描。贴图中没有预画的导航线、轨道阴影或 Tag。富阳选 `floor`，建德选 `floor-jiande`，每种都有 `-1`、`-2` 两个变体。

每厂三种地坪变体共用一圈连续的扫描纹理。边缘的颜色、粗糙度及高度逐像素相接，沿 X 每 2.8 米保留一道伸缩缝。生成湿痕时先在边界内侧衰减水量，再根据同一轮廓生成水膜和潮痕。标准地块四周保留 40 毫米干区，收口地块随实例缩放。检查起飞区时可沿低机位查看跨格高光，并核对标线与标签磨损处的底色。

图集三列两行，每块 1024 × 640，四周各留 16 像素。以每格西南为零，向东、向北的相对位置分别为 u、v，富阳与建德对应行 r 为 0、1。[FarmSitePlan.cpp](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmSitePlan.cpp) 中的 `FarmFloorVariant` 按场地种子与格号选取变体 c 为 0、1、2。相应图集坐标为 `((1024c + 16.5 + 991u) / 3072, (640r + 16.5 + 607(1−v)) / 1280)`。线与 Tag 磨损处可直接看到下方地坪。
