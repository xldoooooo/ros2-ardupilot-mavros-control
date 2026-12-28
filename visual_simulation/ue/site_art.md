# 两厂共用的展示部件

[site_art.py](site_art.py) 生成可在 UE 运行时拼装的部件库。完整布局由场地文件给出，库中只存局部坐标、材质引用、关节和灯具位置。相同资产可供不同廊数、架长及层高的方案复用。独立包加载已生成的文件，运行时无需 Python。

## 导出与验证

在仓库根目录使用[美术环境](requirements-art.txt)。发布双厂展示版时，在同一批次生成六米样板、机体、回光、普通与微距果皮图集、两厂共用部件库和标记字典。这样可以让果形、栽培土、叶片和材质使用同一版数据。

```powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$runs = "F:\UE\Benchmarks\Task10\Art-$(Get-Date -Format yyyyMMdd-HHmmss)"
$data = Join-Path $runs 'data'
& .\visual_simulation\ue\prepare-art.ps1 -Site showcase -Output $data -Python $py
Get-FileHash "$data\site\*", "$data\fuyang\hall-*.png", "$data\fuyang\berries-*.png" -Algorithm SHA256
```

`showcase` 在写入前检查 `fuyang` 和 `site`，任一已存在时请换新批次。布局、装配和回放沿用已核验的 `layouts`、`rigs`、`fields`。将它们放入同一数据根，按[全场说明](full-site.md#构建独立包)用同一版本的 UE 工程打包，带入灯光代码和着色器。只更新部件库时，若同批次已有匹配的样板和图集且不存在 `site`，可单独执行以下两步。

```powershell
& $py -B -m visual_simulation.ue.site_art --output $data
& $py -B -m visual_simulation.ue.site_marks --output $data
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
| `bed`、`tray` | 草莓槽每跨四格，土面基准 −0.006。槽牌与滴灌保留无后缀、`-1`、`-2` 三种组合，每种配四套土面。生菜及番茄苗用穴盘底座，承托面 −0.055 |
| `irrigation`、`riser` | 可选的主管和八个滴头，与槽唇同高程基准。竖管从柱脚延伸至最高供水主管，主管位于槽唇下 0.089 |
| `lamp`、`power` | 灯具和可选线束以正上方板底为原点。三根圆管直径 0.026，标准中心距 0.120，灯罩下沿 −0.046。根据 `fixtures` 中的相对尺寸和位置分配光源与回路，`outer` 表示靠廊的一根 |
| `wall`、`door`、`roof`、`ceiling` | [围护](site_room.py) 墙片长 2，面向 −Y。双门组件宽 3.4，面向 +X，替换对应墙片。顶板宽 1.7、长 2，风口、送风管及工作灯每 3 米一组，挂在顶板下 |
| `rail`、`return` | 双轨各宽 0.045、高 0.035，距廊中心各 0.19。每个回弯占用 0.09 的衔接长度，+X 朝廊内 |

当库含 `lamp-45` 时启用窄架灯具及单株变体，旧库沿用原有装配方式。架深 ≥0.69 用标准灯组，0.55 至 0.69 用 `lamp-55`，两者间距均为 0.120。更浅的支架放不下同样的夹具，0.50 至 0.55 用 `lamp-50`，0.45 至 0.50 用 `lamp-45`，间距分别为 0.1075 和 0.095，线束使用相同后缀。区间下界包含在内，上界不含。深度超过 0.70 的余量留在架中部，避免滴灌管与立柱分离。

每一排的底板、顶板、立柱、端盖和风机只放一次。面向通廊的种植槽、线束与灯组按相邻走廊各装一套。`FFarmSiteInstance` 中的 `Aisle`、`Rack`、`Level`、`Bay` 及跨内的 `Patch` 均从 0 计数，`bNorth` 表示位于通廊北侧的架面。南侧架面绕竖轴转半圈，局部 X 指向西方。灯与作物的位置由每件的 `Placement` 变换，单株排序应以变换后的位置为准。

地坪止于厂房的内侧边界。双门组件自带门槛底板，覆盖门扇下方 107 毫米和两侧踢脚处 55 毫米的凹进部分。墙片两端用 22 毫米折边与相邻墙片收口。改动墙体截面后，用 [test_ue_site_art.py](../../tests/visual_simulation/test_ue_site_art.py) 中的覆盖检查确认门槛和墙角没有透空。

## 草莓栽培土

整厂连续土面用 UV1.x 标记，UV1.y 由两侧供液点和局部高差估算湿润度，仅供展示。近看时 `Soil.ush` 从原有第 57 格高度和粗糙度图取约 62、27 毫米两个尺度的纹理，同时调制法线、底色和高光。细纹按像素覆盖范围过滤，在 0.6 至 1.5 米内逐渐退去。散落颗粒、卷叶和槽沿不做这次叠加。

[soil.py](soil.py) 的 `_relief` 生成每格略偏心的缓坡，调整 `crest` 改变中央堆高，调整 `rolls` 改变大范围起伏。三档共享堆形参数。近景对齐槽口圆角，叠加短波起伏，中远景每格分别用 16、12 个三角形保留缓坡。[industrial.py](industrial.py) 的 `_soil` 控制颗粒簇、纤维和落叶的密度与避让。按实际三角形高度半埋土块、木屑和珍珠岩，少量卷叶和花瓣随地形弯曲。掉落物随槽一次导出，复用既有图集，不参与植株关节或花果统计。

[site_racks.py](site_racks.py) 按槽型、格号和土面编号生成 48 格。部件库末尾追加 `-soil-1` 至 `-soil-3`，例如 `bed-2-soil-1`。本地展示由 [FarmSite.cpp](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmSite.cpp) 按场地种子逐跨抽取，避开上一跨的土面编号。相隔多跨仍会复用。旧库沿用三种基础槽。应用新版须按上文重导部件库并重编 UE，原有图集可复用。仅验土面可在仓库根运行以下命令。

```powershell
& F:\UE\Workspace\Env9\Scripts\python.exe -B -m pytest -q -p no:cacheprovider tests/visual_simulation/test_ue_soil.py
```

## 作物与地坪

[作物](crops.py) 的名字为 `crop-物种-茂盛档-变体`，例如 `crop-strawberry-1-2`。每 0.5 米一簇，原点是槽唇的廊边中点，变体为 0 至 5。草莓偶数变体 2 株，奇数变体 3 株，交替放置形成每米 5 株。生菜和番茄苗均为每米 4 株的参考示例。三种茂盛档用相同变体的固定关节顺序，按稳定的种子和分簇位置在相邻档间选取。分簇内的 `joints` 和 `flowers` 供展示动画定位，详见[作物说明](crops.md)。科研回放另核对物理绑定、布局与版本。

部件库用 `strawberry_leaf_poses=2` 标记六个半米基础变体各自的第二套叶姿，例如 `crop-strawberry-1-2-leaf`。两套叶姿均含四级网格，根、花果和关节表相同。外缘三出叶的叉点高度、张角、伸出和左右垂度有各自的变化。装配时按场地种子、架号、朝向、层和簇位置选叶姿。检查前 20 簇的相同叶姿和相邻两簇组合，再向前 20 簇按一半权重检查相邻组合。视角、帧号、长势和网格级别均不改变选取结果。

`strawberry_truss_seeds` 记录另六个花果变体的种子。每个 `-truss` 件有自己的根和关节，三档长势共享锚点。R82 为两株、三株簇各保留纯叶、只开花和带成熟果的选择。每档仍有 12 套花果、18 种带叶姿的组合。装配时统计每株实际花果数，结合 `compactness` 选择匹配的簇。每层独立选择两株和三株簇的起始顺序，保持 20 厘米株距。避开下两层同列模板，降低近邻和相邻组合再次出现的概率。更换种子后运行 `test_ue_site_art.py` 复查花果分布、冠层轮廓和异档接缝。

本地整厂展示在装配时按场地种子、架号、架面和层号生成独立的基准长势。沿架以距架端的米数为坐标，在 2～5 米的连续变化上叠加 0.5～1 米的局部起伏。覆盖、花量、果量与成熟度各自取样，允许同一段叶片茂盛而槽沿无果。覆盖同时影响冠形和茂盛档，保留两厂各自的长势基准和滑块两端。切换茂盛度不重选花果。自定义单株、外部观察、科研和缺少冠形数据的旧库不启用这一分布。

R83 按沿架序号选半米簇，排除正好四簇前使用的花果模板，两种叶姿按同一模板处理。继续避开下两层同列模板，增加相同间距连续第三次出现和相邻组合复现的代价。沿架序号跨立柱连续。横向外伸另取一组长短尺度的变化，根据 `setback_m` 和 `compactness` 联合选冠形。株距、槽体、立柱和灯具保持原位。

### 草莓展示参数

“设置 → 场景设置 → 作物”中的百分数按 0～1 写入布局的 `presentation`。更改后应用并预览。旧布局缺项时用下表默认值。只有本地整厂展示读取这些选项来改变草莓外观。

| 界面 | 字段 | 默认 | 作用 |
| --- | --- | ---: | --- |
| 结果率 | `fruit_set` | 0.5 | 调低时减少果实及对应小梗，0 不展示果实。调高时优选果量大的簇 |
| 开花率 | `bloom_rate` | 0.5 | 调低时减少已开花朵及其小梗和落点，0 保留花苞。调高时优选开花多的簇 |
| 成熟度 | `ripeness` | 0.5 | 中点保留原有整层和逐果色差，两端向未熟和成熟偏移 |
| 老枯叶比例 | `leaf_age` | 0.15 | 仅在合格的下部内侧小叶中抽取黄化叶，其中约 15% 另有褐色干边 |

前两项控制展示丰度，不能解释成实际授粉率或产量。低于标准时对每个模板按稳定阈值删减花果。高于标准时仍在原部件库内选取，花果共用枝条和模板，调高其中一项可能改变另一项的总数。自定义株距使用单株，缺少整簇优选的增量。调整成熟度、老叶不重排植株。静止和运动使用相同值。旧部件库缺少 `organ_spans` 时无法删枝和设置下部叶龄，需重导。

实例自定义数据第 0 项为运动地址，第 1、2 项分别为叶色冷暖和成熟度。顶点色 A 的 1～253 标记下层内侧候选小叶，254 标记花果关节上的绿色组织，0 和 255 保留。果皮沿用 G 存串内次序。R83b 只对带 254 标记的梗和萼片调色，以免影响共用图块的叶柄、叶脉及成熟叶。修改 `Pigment.ush` 或材质图后按 [UE 说明](README.md) 用 `-Materials -Options @('-CropMaterials')` 重建四份作物材质。调整冠形或种子需重导部件库。离屏整厂检查加 `-FarmGrowthAudit`，在本轮 `-FarmOutput` 下核对 `growth.csv` 中的架面、层、跨、簇、株数、部件名、叶色、成熟度、筛选后的花果数、运动地址、候选老叶数及比例。位置从 0 编号，`north=1` 表示通道北侧。用 `-Explore -ExploreCheck -MapCheck -RenderOffscreen` 验证菜单编辑、复位、撤销和回读。

旧库没有该声明和附加件，继续使用原模型。新库在装配前核对 18 对模型的四级网格范围和锚点，缺件或绑定不符会报错。更新时整套重新导出，保留原 `site` 目录作对照。光照缓存键包含 `scene.json` 和 `geometry.bin`，换库后首次加载会重新核对缓存。

运行时按装配计划分组，每次暂存一个编码段。本地硬件光追仅预建作物前两档，自动或指定粗档时再补齐。光照缓存仍独立流式核验整库摘要。包内的多卷回放和六米样板另行存放，不计入整厂部件库的大小。

立柱冲孔、折边、白色槽唇和风机进风口由导出器在刚性部件 UV2.xy 写入凸边与接缝权重。`Finish.ush` 用这两项控制局部抛光和哑光，保留扫描颗粒。`FarmFloor.h` 将门口、走廊与柱脚位置交给 `Floor.ush`，以世界坐标连续改变环氧地坪的粗糙度。非规则货架布局只保留门口和清洁纹理。改动权重后须重导 `site`，改动上述材质后在仓库根目录依次重建相应资产。

```powershell
$runs = "F:\UE\Benchmarks\Task9\Art-Surface-$(Get-Date -Format yyyyMMdd-HHmmss)"
$run = '.\visual_simulation\ue\StrawberrySim\Source\run.ps1'
& $run -Runs $runs -Name fixture -Build -Materials -Options @('-FixtureMaterials')
& $run -Runs $runs -Name berry -Build -Materials -Options @('-BerryMaterials')
```

叶片用同一份过滤后的高度和实例地址控制叶脉、蜡质反光和簇间色差。果皮按籽粒和籽窝调整粗糙度。每个果皮段前有独立果梗，装配时将同一果串内的顺序写入顶点色 G 通道。本地展示据此与簇地址、关节号共同决定转色位置与冷暖。四档果实必须同序，修改导出器时须复核。风机外壳保留第 58 格颜色，凹凸借用第 40 格模塑 PVC 扫描。金属折边和水膜干燥边界按现有图集改变高光。重建命令见 [UE 说明](README.md)，静止与运动对照见 [光栅说明](raster.md)。

半米草莓簇在导出时按相邻槽段的共同斜面调整叶姿，低叶在接缝上下错开。四级网格共用这套静止姿态，装配顺序和运行时开销不变。新几何需重导作物库。标准半米节距、25 厘米单株节距和两面各 35 厘米净深的静态边界检查见 [test_ue_crop_seams.py](../../tests/visual_simulation/test_ue_crop_seams.py)。单株间距小于 25 厘米、外伸受限导致植株整体内移、脱离静止姿态时仍需另查净空。

自定义密度和无法整簇平铺的短跨用 0.25 米长的单株变体 6 至 8。每面每层先根据整排长度和每米株数计算目标株数，四舍五入后至少保留 1 株，再分配到各跨。草莓靠立柱预留约 0.108 米，密植时跨内实际间距相应调整。相邻跨、上下层的第一簇避开相同变体。展示层的 `FirstPlant` 与 `PlantCount` 只描述该面该层从西向东累计的株序和簇内株数。

地坪从西南角沿 +X、+Y 平铺，每片 2.8 × 1.7，东、北余量单独缩短。地坪顶面比标志平面低 0.0003。两地色板来自原 `slab.jpg` 边缘，粗糙度与起伏来自原环氧地坪扫描。贴图中没有预画的导航线、轨道阴影或 Tag。富阳选 `floor`，建德选 `floor-jiande`，每种都有 `-1`、`-2` 两个变体。

每厂三种地坪变体共用一圈连续的扫描纹理。边缘的颜色、粗糙度及高度逐像素相接，沿 X 每 2.8 米保留一道伸缩缝。生成湿痕时先在边界内侧衰减水量，再根据同一轮廓生成水膜和潮痕。标准地块四周保留 40 毫米干区，收口地块随实例缩放。检查起飞区时可沿低机位查看跨格高光，并核对标线与标签磨损处的底色。

图集三列两行，每块 1024 × 640，四周各留 16 像素。以每格西南为零，向东、向北的相对位置分别为 u、v，富阳与建德对应行 r 为 0、1。[FarmSitePlan.cpp](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmSitePlan.cpp) 中的 `FarmFloorVariant` 按场地种子与格号选取变体 c 为 0、1、2。相应图集坐标为 `((1024c + 16.5 + 991u) / 3072, (640r + 16.5 + 607(1−v)) / 1280)`。线与 Tag 磨损处可直接看到下方地坪。
