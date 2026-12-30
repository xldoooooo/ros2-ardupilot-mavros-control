# StrawberrySim 实时光栅与高帧率光追

将整个 Windows 目录解包到可写位置。场景、装配、照明计算和回放都能在本机运行。数据准备和录像版本见[全场说明](full-site.md)，帧率复验见[桌面路线](raster-metrics.md)。

## 启动与切换

在解包目录打开 PowerShell。下列命令各自启动一个窗口，从主菜单选择富阳、建德或样板，退出后再试下一条。

```powershell
.\ExploreRaster.cmd -Airframe=04
.\ExploreHardware.cmd -Airframe=04 -SiteFullLights
.\Explore.cmd -ExploreDefaults
```

- `ExploreRaster.cmd` 传入 `-FarmRaster -noraytracing`，在 D3D12 创建设备前禁用硬件光追。`ExploreHardware.cmd` 明确选择硬件模式。设备或驱动不可用时回到实时光栅，界面给出原因。
- 带 `-PlantCache` 的全场包可用 `ExploreFastRT.cmd` 显式选择「高帧率光追」。富阳内置整厂启用混合照明，建德、样板和外部观察按常规硬件光追处理。图形设置里保存的模式值 0、1、2 依次对应硬件光追、实时光栅、高帧率光追。
- `Explore.cmd` 读取用户保存目录中的 `Explore.json`。旧存档未指定渲染模式时沿用原入口。加 `-ExploreDefaults` 可按默认值启动。
- 可在图形设置内查看生效路径。先保存编辑，再应用渲染模式，确认后重启，取消可留在当前模式。更改 Lumen 硬件选项只影响硬件模式下的 Lumen。
- 重启后的首次照明计算若中断或失败，可在同一场地重选原模式。查看说明或取消退出会保留待恢复的灯路与镜头。换模式或离开选择页会放弃这一请求。布局或录像身份不符时不会套用旧状态。外部观察需要主动确认重连。
- 正式测试用 04 号机、质量 2、100% 内部尺寸和场景默认密度。最高档另测。普通操作的 60 帧上限和不限帧测量分别统计。

### 富阳高帧率光追

主视图保留 Nanite 植株和原有叶果材质。按灯路复用静态叶果遮挡与两次漫反射的近似结果，调光时重组系数。直射仍实时计算，使用解析灯带和分区投影。投影图单独使用第三级植株网格，跟随下洗更新受影响的区域。顶灯对机体分段采样，地面高光在粗糙度变化处平滑过渡。机身、地面和槽沿的明暗可能与常规光追不同。

本模式由 Lumen 硬件光追计算反射。精细档保留原生反射分辨率，其他反射选项使用半分辨率。常规档的 Lumen 漫反射与 MegaLights 在此场景停用。可用 `-ExploreTiming` 检查 `explore-cvars.csv`，应有 `hwrt=1`、`reflections=1`、`hit_lighting=2`、`gi=0` 和 `megalights=0`。

「最高画质」使用「精细」植被。本地整厂展示以所有活动视角中需要细节最多的一个为准。标准尺寸的草莓在 16∶9、78° 水平视角下，光栅约 11.9 米内、硬件光追约 14.2 米内使用原始网格，更远只切换到保留正背和叶缘的双壳网格。后退时延迟 8% 切换，缩小视角、放大植株或主视口高度超过 2160 像素时相应推远。光追与主视图同步换网格。「自动」仍使用四级网格。硬件光追预建前两档，首次需要自动或后两档时再读部件库补建，远处切换双壳不会触发读盘。

本地整厂按每簇的关节绑定判断形变。只要有一项平移或扭转非零，就用带形变的材质并保留原实例地址。回到静止后保留三次源帧更新，为前一帧的速度及短暂停顿留出余量。静止材质复用同一套图集、参数和颜色变化，省去顶点形变及形变法线旋转。硬件光追保留原有射线形变距离和位移阈值，单独分批更新加速结构。小幅或远处运动仍在主视图生效。光栅阴影按当前帧判断，静止簇只提交位置和实例矩阵等实例数据。三管照明共用一次有效灯段遍历，分别计算各管投影，省去零权重方向的阴影采样。

## 编辑和照明

在编辑副本中选中架排，平面图随拖动更新灯具位置，下方显示架灯高度、灯路数和重建状态。既有巡检协议要求东西向正排。可以将有问题的旋转、重叠或净空不足方案保存为草稿，修正后再应用。超出本机灯位精度的厂房边界或净高会在载入前拒绝，导入单位为米。

应用时先校验布局和回放身份，安排整图照明计算。旧场景保留到计算成功，进度界面允许取消。结构变更后要在平台重新生成几何、器官绑定、净空和航线，并录制与新版场地一致的数据。可先看静态预览。外部观察不修改仿真。

缓存位于 UE 用户保存目录的 `FarmLightCache` 下，按布局内容和修订、种子、几何与材质输入、灯位和灯路以及算法版本区分。写入唯一临时目录、回读校验再发布。旧版、截断或校验失败会触发重建。退回菜单后可关闭程序，删除对应缓存再启动，导出的布局不含缓存路径。

标准全厂每廊两侧各六层加一路顶灯，共 65 路。六米样板 13 路。自定义场地由相邻架排的层数决定。调光、漫游、暂停与下洗直接复用系数。

## 机载灯

在展示画面按 `L` 切换。默认关闭。以下示例选用 04 左云台，载入本地场景时开灯。

```powershell
.\ExploreRaster.cmd -Airframe=04 -FarmSpot -SpotParent=gimbal2 -SpotMM=0+24+10 -SpotRPY=0+25+90 -SpotUnit=cd -SpotIntensity=130 -SpotRGB=1+.96+.90 -SpotInner=11 -SpotOuter=27 -SpotRangeM=2
```

| 参数 | 含义 |
| --- | --- |
| `SpotParent` | `body` 为机身，04 的 `gimbal2` 为左云台，`gimbal` 为右云台 |
| `SpotMM`、`SpotRPY` | 相对父节点的前、左、上坐标，单位 mm。滚转、俯仰、偏航用度。三项用加号分开 |
| `SpotUnit`、`SpotIntensity` | 坎德拉 `cd` 或流明 `lm` 及正强度 |
| `SpotRGB` | 线性 RGB，分量在 0 到 1 之间 |
| `SpotInner`、`SpotOuter`、`SpotRangeM` | 内外半锥角用度，作用距离用米 |

同一姿态的展示镜头共享这盏灯。它使用局部投影阴影，属于展示原型，不写入装配协议或科研相机。

## 开发与复验

从 [Strawberry 模块](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/) 和[光照着色器](StrawberrySim/Plugins/Strawberry/Shaders/Private/) 开始。距离在导入处从米转成 UE 厘米。

| 阶段 | 修改位置 | 需要保持的行为 |
| --- | --- | --- |
| 进入程序 | `Strawberry.cpp`、`FarmSettings`、`FarmRestart` | 在 PostConfigInit 决定硬件能力请求。展示路径单独配置，保留科研入口。跨模式用一次性重启信息，核对地图、回放绑定、步号、相机与灯路后恢复 |
| 应用布局 | `FarmMapEdit`、`FarmSitePlan`、`FarmLightingJob` | 草稿可以暂时无效。校验通过后才开始生成。取消时旧地图可继续使用。修改布局校验规则时同步检查预览、应用和导入 |
| 静态回光 | `FarmLightCache`、`FarmTransfer`、`FarmTransport` | 每路独立计算。静态网格与植株统计包络只参与预计算，沿两段反射路径累计回光。每格最多存 12 组灯路编号与半精度权重。改变布局规范化规则、材质输入或积分方法后更新版本键 |
| 实时着色 | `FarmSiteLights`、`FarmRaster`、`FarmTransfer.usf`、`FarmLighting.usf` | 按线性灯路强度合成体积回光，单独保存顶灯分量。延迟阶段按廊道累加有限长管光源，处理槽壁遮挡、双面透光、近接遮蔽、金属与玻璃反射 |
| 动态投影 | `FarmShadow`、`FarmShadow.ush`、`FarmShadow.usf` | 每帧读颜色通道所用网格和器官形变数据。近处三管独立投影，槽沿和顶灯分别从侧面、上方投影。机身和旋翼按同一源时间更新。修改图集时同步调整窗口步长、裁剪面、过滤边界和行列上限 |
| 展示镜头 | `FarmRigPreview`、`FarmOptics`、`FarmSpotlight` | 在本地预览取样前就位，所有镜头共用当前源帧和机载灯世界姿态。装配、科研图像交付和本地预览分别核验 |

投影图集由主视角、预览镜头和机体共用。每个窗口先为中央灯管估算覆盖，再按距离和可见范围分配侧管、槽沿与顶灯。图集接近高度上限时，在同一像素预算内渐退权重。顶灯的投影比灯管窄，需独立选择重叠窗口，CPU 裁剪同时保留两者的接收范围。远处逐渐改用冠层厚度估计透射，避免烘入叶片静止轮廓。局部探针近似屏幕外的环境，不能还原全部镜面细节。

### 一次进场检查多组机位

只在同构建、同地图、同一渲染路径、同灯档和同画质的离屏取景中使用 `-RefBatch`。先按[场地说明](full-site.md)准备数据。在仓库根目录用已备好的批次目录执行下例，第三个机位回到起点以检查残留状态。

~~~powershell
$runs = 'F:\UE\Benchmarks\Task10\MyBatch'
$run = '.\visual_simulation\ue\StrawberrySim\Source\run.ps1'
$name = 'ref-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
$csv = "$runs\$name.csv"
@(
    'frame,x_cm,y_cm,z_cm,pitch,yaw,roll,hfov,focus_cm,f_stop'
    '0,949.46,-341.09,144,-9.64,1.135,1.9,34.3591,255,9'
    '150,936.61618,-341.45996,145.08822,-9.69563,1.20721,1.91288,42,230,5.6'
    '0,949.46,-341.09,144,-9.64,1.135,1.9,34.3591,255,9'
) | Set-Content -Encoding ascii -Path $csv
& $run -Runs $runs -Name $name -Capture -Options @(
    '-Explore','-ExploreDefaults','-ExploreCheck','-SiteCheck','-ReferenceCheck',
    '-Site=fuyang','-Airframe=04','-SiteMaximum','-SiteFullLights','-ForceRes',
    '-FarmRaster','-noraytracing','-ExploreTiming','-ExploreViewTrace',
    '-ResX=2160','-ResY=3840','-SiteSettle=30',"-RefBatch=$csv","-UserDir=$runs\$name-user")
~~~

使用固定表头、十进制数字和 1 至 100 行绝对机位。源帧从 0 起算，未绑定回放的布局只能填 0。位置用 UE 厘米坐标，角度用度，水平视场在 [1, 180) 内，对焦距离 0 表示关闭景深，光圈范围为 f/1 至 f/32。不要同时传 `-SiteViews`、单机位 `-Ref…` 参数或其他检查模式。

核对 `render.rc` 为 0、`explore-check.txt` 为 `passed`，按 `reference-batch.csv` 行序逐一检查 `site-00.png` 起的原图、`explore-events.csv` 的源帧与眼位、`explore-views.csv` 的投影和 `explore-cvars.csv` 的运行设置。每张都重设镜头、运动历史和植株细节选择，独立经过完整的稳定帧。两次切镜之间按八帧采样周期补齐间隔，补帧在新镜头开始前完成。进程、贴图驻留、照明缓存和引擎采样序列仍会共享，像素可能有微差。怀疑历史依赖时交换次序并用原单机位入口复核。

性能测量、首遍与热跑、冷启动、缓存故障、实际输入与重启回退继续独立运行。此入口不生成 `benchmark.csv`，不能用于计算正式帧率。

### Win64 静态草莓 Nanite

带缓存的展示包用 `ExploreNanite.cmd`，原光栅入口 `ExploreRaster.cmd` 可作对照。硬件光追入口为 `ExploreHardware.cmd`，加 `-FarmNanitePlants` 对照静态植株 Nanite。开关只作用于本地整厂静止草莓的前两档。关节开始运动时，组件使用完整回退网格和当前场地的形变材质。灯管投影仍取完整网格。外部回放和科研路径不启用。

用新的 `$runs` 批次，先按上文备好 `data`，令 `$run` 指向本仓 `StrawberrySim/Source/run.ps1`。改过静态材质图时先用独立轮次 `-Materials -Options @('-StillMaterials')` 重建材质。按下列顺序在 HZ 构建。

```powershell
foreach ($site in 'fuyang','jiande') {
  foreach ($vigor in '0.5','1') {
    $id = "bake-$site-" + $vigor.Replace('.', '')
    $opts = @('-Explore','-ExploreDefaults','-FarmRaster','-noraytracing','-FarmNanitePlants',
        "-Site=$site",'-Airframe=04','-SiteMaximum',"-BenchVigor=$vigor",'-BenchScale=100',
        '-FarmBenchmark=free','-BenchFrom=33.3','-BenchDuration=0.36','-BenchCaptureFPS=30',
        "-UserDir=$runs\$id-user")
    & $run -Runs $runs -Name $id -Capture -PlantCache -Options $opts
    if ($LASTEXITCODE) { throw "Bake failed for $id" }
  }
}
& $run -Runs $runs -Name R93 -Package Win64 -WinShipping -PlantCache -Options @('-Sample','-Explore','-Sites')
```

`-PlantCache` 在预检后临时将 `Content/Farm/PlantCache` 联接到本批次的 `PlantCache-v3`。串行执行，退出时解除联接，生成的网格不进 Git。关节编号位于 UV1.x，禁止自动生成光照贴图覆盖 UV1。静态材质只对 UV3.y 的离散表面编号取整。花果筛选后按完整顶点、索引与果皮槽匹配缓存，缺项按原网格绘制。细节页按共享模板常驻，避免转弯时叶片延迟出现。更改烘焙规则时更新缓存目录、资产名前缀和脚本校验。用 `-FarmGrowthAudit` 查 `plant-meshes.csv` 的候选、有效网格和回退数，另查 `growth.csv` 与 `crop-batches.csv`。网格命中数不代表逐帧可见数。

v3 按原常规植株的方式构建，不额外生成植株 Lumen 表面缓存卡片。这样跟飞下洗引起批次变动时不会反复重绘这些卡片。保留刚性场地缓存、植株命中点着色和完整回退几何。可在 `crop-batches.csv` 查看 `instance_cards`（按实例展开的卡片总数），整厂草莓应为 0。旧 v2 模板需重烘。

整厂光栅主视图沿灯轨以整像素移动投影。Nanite 入口允许静止灯管、槽沿的投影复用上一张深度图的交叠区域。逐行核对投影参数、位置、网格缓冲和每个实例的变换，形变或不匹配即重画整行。进入新列的三角形整簇重画。飞机、顶灯方向、额外相机始终重画。当前关节位移和最长加权力臂限定形变投影范围。用 `-NoFarmScroll` 关闭这两项，用 `-NoFarmMotionBounds` 仅关闭范围收紧。对照时保持 `-FarmNanitePlants`，不要改灯档、回放或内部分辨率。

### 硬件光追对照

本地 `-FarmBenchmark` 可用 `-BenchVigor=1` 调整展示茂盛度，范围 0 到 1，省略时仍校验 0.5。先匹配原场地和回放，再调整植被、计算照明。每米 5 株不变。补光 100%、顶灯 40% 用默认灯档，勿加 `-SiteFullLights`。基准外用布局编辑器调茂盛度。

光追 Nanite 要求 `r.RayTracing.Nanite.Mode=0`，光追代理共享唯一的完整几何层级且三角形数与源网格相同。缺少缓存或不满足条件时保留常规网格。主视图的 `-FarmHardwareOcclusion` 独立控制实例剔除，保留光追场景的屏外投影物。`-FarmAsyncBuild` 在支持的设备上将加速结构构建放到异步计算队列，形变范围、位移阈值和每实例更新不变。两项均需显式启用。

```powershell
$base = @('-Explore','-ExploreDefaults','-ExploreTiming','-ExploreViewTrace','-NoScreenMessages',
    '-ForceRes','-ResX=3840','-ResY=2160','-Site=fuyang','-Airframe=04','-SiteMaximum',
    '-Bench4K','-BenchScale=100','-BenchVigor=1','-FarmBenchmark=free','-BenchFrom=31','-BenchDuration=5')
foreach ($id in 'raster','rasterN','hardware','hardwareN') {
    $opts = $base + "-UserDir=$runs\$id-user"
    if ($id.StartsWith('raster')) { $opts += @('-FarmRaster','-noraytracing') }
    else { $opts += '-FarmHardware' }
    if ($id.EndsWith('N')) { $opts += '-FarmNanitePlants' }
    & $run -Runs $runs -Name $id -Game R93 -Window -Measure -Options $opts
    if ($LASTEXITCODE) { throw "Failed $id" }
}
```

实显须处于交互桌面并记录前台焦点。高 DPI 屏在每轮独立 UserDir 的 `Saved/Config/Windows/Engine.ini` 中设 `[/Script/Engine.UserInterfaceSettings]` 下的 `bAllowHighDpiWhenUnattended=True`，核对 `explore-views.csv`。跟飞用 `-FarmBenchmark=follow -BenchFrom=8`。同机位另开离屏进程，去掉 `-Window -Measure`，指定相同的起点、短时长、`-BenchCaptureFPS=60 -FarmGrowthAudit`。计时不要混入读回。开发版分项耗时用 `-Capture -FarmTiming`，查 `passes.csv` 的 FarmOrdinal 与路线 ordinal 加一对齐。最高档茂盛度 1 的短段保留独立统计，原 64 秒验收口径不变。

带缓存的包用 `ExploreHardwareNanite.cmd` 启动，等同 `ExploreHardware.cmd -FarmNanitePlants -ExploreGrid32 -FarmAsyncBuild -SiteMotionBatch=1 -FarmAdaptiveLighting`。保留用户保存的画质和布局。UE 5.9 在实例数改变时会重建整批动态光追几何。每批只放一个需独立形变的植株簇，限制反复重建造成的显存峰值。静止批次、形变范围与位移阈值不变。需对照原分批时，从原光追入口带前三个参数启动。

单独加 `-ExploreGrid32` 可细化命中点光源网格，无需计时，不改探针间距、光线采样数和反射分辨率。Windows 展示计时另可单独试 `-ExploreAsyncLumen`、`-ExploreSortTraceTiles`、`-ExploreTraceGroup16`、`-ExploreAsyncLightSamples` 或 `-ExploreReflectionTiles4`。在 `explore-cvars.csv` 核实工作队列与分组，结合 GPU 总耗时判断收益。

### R94 硬件光追单项对照

沿用上面的 `$base`、独立 UserDir 和 DPI 设置。共同参数为 `-FarmHardware -FarmNanitePlants -ExploreGrid32 -FarmAsyncBuild -SiteMotionBatch=1`。本地整厂计时每次只追加下表中的一个参数。实验不写画质预设，普通启动不启用。Win64 打包可在 `-Options` 中增加 `"-FarmData=$previous\data"`，指向已验证的完整场地目录。预检、样板和整厂均从同一目录读取，省去中转副本。

| 单项参数 | 与原硬件光追的区别 |
|---|---|
| `-FarmCircuitCache` | 混合照明。按灯路复用静态投影和间接光系数，实时更新灯档、运动遮挡与直射着色。关闭原灯池和 Lumen 漫反射，保留独立硬件反射。 |
| `-FarmBounceCache` | 混合照明。只替换间接光，MegaLights、灯池和体积雾保留。 |
| `-FarmLayerGrid` | 前向光源网格深度分层从 32 增至 64，沿用层板深度和矩形光源边界筛选。 |
| `-FarmShelfGrid` | 在既有 6 层世界光源网格前增加半宽 80 cm、单元 5 cm 的一级。 |
| `-FarmScreenFirst` | 先用全分辨率屏幕深度判断近处遮挡，未决光线仍交硬件追踪。 |
| `-LightDownsample=1`、`-FarmHalfSamples`、`-ProbeSpacing=48` | 分三轮测试直射光 2×1 采样重建、直射光每像素 2 样本、间接光探针间距 48。核对 `explore-cvars.csv` 的采样、时空滤波和分辨率。 |
| `-FarmFarIndirect`、`-FarmFarRays` | 分两轮测试静止远景 LOD1 的独立 LOD2 射线网格。前者只用于间接光和反射，后者还用于阴影。主视图、近景、动态批次保持原几何。检查 `crop-batches.csv` 末三列的簇数和实例三角形数。 |

离屏截图用 `-Capture -PlantCache`、原场地路径和 `-FarmGrowthAudit`，不带 `-FarmTiming`。近果、转廊、下洗分别用 free 33.3 秒起 0.36 秒 60 帧/秒、free 31.7 秒起 0.74 秒 30 帧/秒、follow 9 秒起 0.36 秒 60 帧/秒。近果另加 `-BenchLightPulse`，按 0 起始帧编号在第 5 帧全关、第 13 帧复位，并调用与调光界面一致的历史重置。此项只接受至少 18 帧的离屏截图。复用同一 UserDir 可检查 `FarmTransfer hit`，加 `-SiteLightCheck` 核对灯路隔离、输出与复位。

### R95 调光、回光与阴影对照

继续用 R94 的原硬件光追组、相机和灯档。新增开关仅供本地展示计时。日常入口不带这些开关。复跑时将上文的 `-Game R93` 换成同批次已打包的版本。只烘焙程序与植物模板时，用 `-Package Win64 -WinShipping -PlantCache`，在运行参数中显式传入 `"-FarmData=$previous\data"` 和 `"-Samples=$previous\samples"`。这里 `$previous` 指向同一场地完整包的 Windows 目录。开发版 GPU 计时改用 `-Capture -PlantCache` 及 `-Options` 内的 `-FarmTiming`。全程将起点和时长分别改为 0、64 秒，冷、热两遍均不写画面。

以下三项各自独立，按单项、组合、组合加保护的顺序测试。

| 变化 | 参数 | 核对项 |
|---|---|---|
| 辐射缓存更新 | `-ExploreProbeUpdates=75` 或 `-ExploreProbeUpdates=32` | 每帧探针更新预算从 150 降到 75 或 32。保留间距 32 和命中点着色 |
| 近距遮蔽 | `-FarmAOReuse` | 2×2 重建。检查 `ao_hw=1`、`ao_divisor=2` 和 `ao_history=1` |
| 直射光 | 分开试 `-LightDownsample=1` 和 `-FarmHalfSamples` | 前者 2×1 重建，后者保持原采样网格，每像素 4 → 2 样本 |

上述实验可加 `-FarmLightRecovery -FarmRecoveryFrames=4`。调光时对参与实验的项目恢复最高档采样，从最后一次灯值变化起计 1～8 帧，省略帧数时为 8。再次变化重新计时。屏幕比例、主视图几何和材质不变。

配合 `-FarmAOReuse`，在同一保护时长下另加 `-FarmKeepProbeBudget`。仅恢复近距遮蔽时，保持直射原样，比较逐帧 `ao_scale`、`probe_updates`、复亮后一秒内最长显示间隔及叶缘和槽沿。检查转动保护重叠时，遮蔽直到两种保护均结束才回到 2×2。比较下列两组，不在实显计时中读取截图。

- 计时用 `-FarmBenchmark=free -BenchFrom=31 -BenchDuration=5 -BenchTimedPulse`。冷、热两轮各在第 2 秒关灯，2.5 秒恢复。实际生效时刻取首个跨界帧。
- 离屏用 `-FarmBenchmark=free -BenchFrom=32.6875 -BenchDuration=2 -BenchCaptureFPS=16 -BenchLightPulse -FarmGrowthAudit`。第 5 帧关灯、第 13 帧恢复。核对 `benchmark.csv` 的 `circuit_mean`、`direct_grid`、`probe_updates`、`ao_scale`、`direct_spp`。调光后单独检查复亮首帧、保护结束帧及其后数帧。

另两项单独测试。`-FarmFineTiles` 将前向光源格从 64 缩到 32 像素，保留世界网格。`-FarmHitFeedback` 试用 UE 的射线命中反馈来调度动态几何更新，检查 `rt_feedback`。跟飞 9 秒起 60 帧/秒的第 4、14 帧出现大片异常叶影，不用于正常展示。

转动保护在 `-FarmAOReuse` 基础上加 `-FarmGuardAO`。相邻两帧镜头旋转超过水平视角的 1% 时恢复原生近距遮蔽，并维持到最后一次触发后的第 4 帧。调光与转动保护均结束才允许降采样。检查 `benchmark.csv` 每帧的 `ao_scale`，1 为原生，2 为重建。用 free 的三段 60 帧/秒截图复核。

- 快速回头从 15.04 秒起取 0.48 秒，检查第 22 帧右上顶板及灯管边缘。
- 转动结束从 15.38 秒起取 0.6 秒，检查切回重建时是否闪烁。
- 侧看果实从 45 秒起取 0.36 秒，检查白果、转色果、叶脉和支架。

`-FarmFoliageHits` 单独允许 Lumen 间接光探针使用叶面屏幕命中，核对 `gi_screen=1`、`skip_foliage=0`。MegaLights 仍取 `screen_first=0`，主视图和硬件射线场景不变。

用 `-FarmPlateGrid` 单测货架底板遮挡。场地导入时核对 deck 网格的上下表面，按各跨实际变换生成长方形。只处理单视图、水平面光源和未旋转的底板。基础通道后，将整个发光面与受光网格八角的连线投到底板上。仅当交点全部落在同一块板的内部才从该网格的 MegaLights 候选表移除这盏灯。保留接缝、首末深度层、同格其他灯、世界灯光表和全部光追几何。`passes.csv` 的 `GPU/FarmPlateGrid` 计入额外成本。只在独立诊断中叠加 `-FarmPlateAudit`，按 `FarmPlateCounts` 读取参与判断的网格与灯引用数。引用数与实际出射光线数分开统计。升级引擎要核对 UE 5.9 前向光源数据排列、16 位索引、单元表头与回调顺序。

再加 `-FarmReceiverPlate` 单独检查受光点上方的板。网格中心只用于查找候选板，实际剔除仍须满足整个体积的遮挡条件。低空返程用 `-FarmBenchmark=follow -BenchFrom=50 -BenchDuration=5`，顺序为原光追、灯下底板、两侧底板。两处筛选都不修改灯具强度、灯路、阴影分辨率或动态投影物。

单独跑 `-FarmSurfaceGI`，只让 GI 射线读取 Lumen 表面缓存，反射仍在命中点着色。再分别在原光追和该试验中加 `-FarmCropCards`，在首批实例注册前为加载的植株模板建立表面卡片，检查 `crop-batches.csv` 的 `instance_cards`、下洗区的 `LumenSceneUpdate` 和近果亮度。v3 模板可能已分配空卡片对象，应核实实际张数。富阳 3600 个实例各 6 张，合计 21600 张。此项仅影响当前计时进程，不回写已烘焙的植物模板。

短段之外用 64 秒原速回放对齐最慢区间。取图另起进程，free 从第 3 秒起取 5 秒、每秒 12 帧，follow 从第 50 秒起取 5 秒、每秒 10 帧。统计热跑最慢五秒时以整秒为起点每次滑动一秒。

**混合照明单列**。先分别跑 `-FarmBounceCache` 和 `-FarmCircuitCache`。按下表每次只加一项，与上一步和原光追分别比较。

| 实验 | 追加参数与作用 |
|---|---|
| 仅缓存回光 | `-FarmCanopyReturn` 保留叶片遮光投影，不再叠加直射。另加 `-FarmLeafReceivers` 可按受光叶片范围裁剪投影 |
| 两种缓存 | `-FarmStaticAO` 保留原静态遮蔽强度，`-FarmFloorReturn` 取消地面重复增益，`-FarmUpChroma` 按受光面方向近似向上反射的叶片色度，沿用 `-LeafReturnChroma` |
| 整套灯路 | `-FarmLineEnergy` 校正线积分单位，再加 `-FarmLeafBeam` 校正叶面直射。`-FarmExitCanopy` 单独评估远处跨廊灯光穿过源端冠层的损失 |
| 投影复用 | `-FarmShadowRegions` 按区段失效，再加 `-FarmRestDepth` 分离静止和动态深度。`-FarmLedgeBounds` 单独约束槽沿投影。只在取图时加 `-FarmProjectionAudit` 查看各方向的提交三角数 |

### 诊断开关

使用新输出目录，从同一场地、同一源时刻、同一机位和灯档起跑。保持曝光及画质不变，每次只改一项。正常交付和正式实显测量均不用以下开关。

- `-NoFarmDirect`、`-NoFarmBounce`、`-NoFarmContact`、`-NoFarmGlints` 分别关闭直射、静态漫反射回光、自定义接触遮蔽、灯具高光与反射探针。孤立分析时需要同时查看 UE 自身的环境光遮蔽。
- `-NoFarmShadow` 关闭货架光照的动态投影，`-NoFarmLedge`、`-NoFarmCeilingShadow` 可分别隔离槽沿与顶灯方向。
- 整厂本地光栅主视图按当帧视锥收紧三根灯管的投影范围。沿灯轨保留采样半径 126 cm 内可见的受光点、斜射偏移和滤波余量，屏外投影物仍按投影坐标判断。顶灯、槽沿、机身和旋翼各走原路径。`-NoFarmTubeClip` 只停用这一步。用同包 `-FarmBenchmark=free -BenchFrom=31 -BenchDuration=5 -Bench4K -SiteMaximum -BenchScale=100 -SiteFullLights` 复查富阳转廊。另开离屏进程加 `-BenchCaptureFPS=30` 比画面。
- 在桌面缩放 150% 的 4K 屏上，`run.ps1 -Window -Measure` 的无人值守模式可能只获得 2560×1440 视口。为本轮指定独立的 `-UserDir`，在该目录下 `Saved/Config/Windows/Engine.ini` 的 `[/Script/Engine.UserInterfaceSettings]` 节写入 `bAllowHighDpiWhenUnattended=True`。每次重建测试目录后重新设置。用 `-ExploreTiming -ExploreViewTrace` 核对测量区间的 `explore-views.csv` 与 `benchmark.csv`，仅统计实际分辨率和内部比例均匹配的结果。
- 富阳本地展示可加 `-FarmFloorCoat` 试验树脂下的颜料随视角变化。默认关闭。光栅和硬件光追的主视图共用地坪材质，光追次级射线保留原值。改 `Floor.ush` 后用 `Source/run.ps1 -Runs <新批次目录> -Name Floor -Materials -Options @('-FixtureMaterials')` 重建 M_Farm。检查第三廊地坪、湿痕和门前标线，固定灯档和曝光。该参数不修改灯具强度或科研取景。
- 整厂光栅沿用 GPU Scene 实例剔除。后退超过 2 毫米、横移超过 1 厘米、总位移超过 15 厘米、上方向变化超过 0.25°、切镜、换镜头或多视图都暂停使用历史遮挡。连续两次满足条件后恢复。视线每帧可连续转动至 3°，长焦按水平投影系数进一步收紧。超过 0.25° 时，在 UE 读取上一帧的最远深度金字塔前把各级视口边缘一个纹素置远，避免把刚进入画面、上一帧只露出部分包围盒的实例误判成全遮挡。此时也丢弃上一帧逐实例查询。插件的 `FarmOcclusion.cpp` 使用 UE 5.9 Renderer 私有视图状态，升级引擎先核对回调顺序、历史纹理和视口坐标。
- 视线稳定时，UE 再用逐实例深度查询过滤仍被遮挡的包围盒，减少深度和基础通道的重复提交。两遍继续保留。用同一包分别加 `-FarmLegacyTurn`（原 0.25° 策略）、`-NoFarmQueries`（只改转弯遮挡）和不加开关（默认）。`-NoFarmOcclusion` 跳过插件临时设置。用 `-ExploreTiming` 查 `explore-cvars.csv` 的 `instance_occlusion` 和 `instance_queries`，两列只表示采样时开关。富阳从 31 秒起跑 5 秒，建德从 39 秒起跑 5 秒。离屏定帧对照另用 `-BenchFrom=30.4 -BenchDuration=3.6 -BenchCaptureFPS=30` 或建德 `-BenchFrom=39.7 -BenchDuration=2.4 -BenchCaptureFPS=30`。全程保持相同回放、分辨率、灯光和缩放。
- 主画面看不见的叶片仍可参与动态投影。仅当簇内绑定关节本帧的位移和扭转全部为零时，阴影通道才跳过该簇的变形取样并收紧包围范围。`-FarmFullCasters` 可恢复完整取样和形变余量，便于逐帧对照。
- 本地整厂加 `-FarmAllMotion` 让所有录制植株都用形变材质，或在「精细」档加 `-FarmFullDetail` 锁定原始网格。硬件光追加 `-FarmEagerPlants` 预建四档。三项合用可在同版材质下对照旧的植被策略。`-SiteCheck -SitePlantLod=1` 强制原始网格，设 0 验证自动四档。以同一批 `-RefBatch` 对比叶缘和前景，再用独立的 `-FarmBenchmark` 测帧时间。
- `-FarmGrowthAudit` 在关闭场地时另存 `crop-batches.csv`。各次更新的 `lod0…3` 为各档簇数，`rest`、`view_motion`、`trace_motion` 分别为静止、仅主视图形变和光追同步形变的簇数，`models` 为已建作物网格数。`instance_triangles` 按实例求和，包含屏外植被，不代表 GPU 实际绘制量。
- `-FarmSSR` 强制使用屏幕空间反射。`-NoReflections` 关闭反射模式。`-NoFarmProbes` 在原先选用局部探针的档位禁用探针。
- 在富阳标准回放的离屏 `-ExploreCheck -SiteCheck` 运行中加入 `-LightingJourney -RetryRendererCheck`、`-FarmRaster -noraytracing` 和独立的 `-UserDir`，可检查取消重建后查看说明、取消退出、重选原模式和恢复暂停视角。此项向已载入的场地注入待核验状态，跨进程重启另在桌面验证。
- 在 04 六米样板离屏 `-Explore -ExploreDefaults -ExploreCheck -SiteCheck -Airframe=04 -DensityLegacy -SpotCheck -SpotParent=gimbal2 -SpotPass` 中，只开第三层单侧架灯。从固定槽板机位拍摄第 230 至 300 帧，每帧显示一次再以每帧显示两次复跑，另含停桨、起桨、远离与回跳。按 `spotlight.csv` 的 `side-*` 事件和文件序号核对 221 张图。另起一进程加 `-NoFarmShadow` 作为配对对照。`-SpotPass` 与 `-SpotPulse` 互斥。

### R96 富阳硬件光追浏览

在 `ExploreHardwareNanite.cmd` 后加 `-NoFarmAdaptiveLighting` 可单独回退本次照明优化。普通光追、光栅、外部观察、建德和科研路径维持原设置。仅本地富阳展示且所有候选植株均加载 Nanite 时，`FarmSite` 才开启自适应采样。关闭场地会还原原先的控制台变量。比较两组时关闭 R95 的独立试验开关。

静稳时将每帧辐射缓存探针更新预算由 150 调至 32，近距遮蔽按每轴二分之一采样并重建。主画面、反射和 MegaLights 直射采样保持原样。相邻帧转角超过水平视角的 1% 时，近距遮蔽恢复原生，最后一次触发后再保持四帧。每次灯路亮度变化从当帧起恢复两项原始采样四帧，连续调光会延长保护。全部灯路关闭期间持续使用原采样，以免间接光消退过慢。复亮后重新计四帧。在调光菜单暂停移动时仍更新计数。

复测用同一个 Win64 程序与场地。沿用 R95 的 `run.ps1`、独立用户目录和数据路径，在 `-Options` 中传入 `-Explore -ExploreDefaults -ExploreTiming -ExploreViewTrace -FarmHardware -FarmNanitePlants -ExploreGrid32 -FarmAsyncBuild -SiteMotionBatch=1 -FarmAdaptiveLighting -Site=fuyang -SiteMaximum -Airframe=04 -BenchVigor=1 -Bench4K -ResX=3840 -ResY=2160 -ForceRes -BenchScale=100 -BenchFrom=0 -BenchDuration=64`，分别配 `-FarmBenchmark=free` 或 `-FarmBenchmark=follow`。关闭组只加 `-NoFarmAdaptiveLighting`。

用 `-Window -Measure` 核同进程 PresentMon 的冷、热两轮。分项另跑离屏。检查启用组 `benchmark.csv` 的 `probe_updates`、`ao_scale` 和 `circuit_mean`。复测关灯与复亮时改用 free 的 31 至 36 秒段并加 `-BenchTimedPulse`。动态画面按 R95 的定帧方法独立取图。

### 固定灯具与连续货架遮挡试验

沿用 R96 开启自适应照明的参数。在本机硬件光追计时进程中按下表逐项叠加，不改用户预设。先测跟飞返程 50–55 秒、跟飞下洗 8–13 秒和自由转廊 31–36 秒，再测两种视角各 64 秒。开发版用 `-FarmTiming`，Win64 实显单独用 `-Window -Measure`。取图关闭计时并指定固定帧率，例如返程 `-BenchFrom=52.25 -BenchDuration=1 -BenchCaptureFPS=20 -FarmGrowthAudit`。

| 组别 | 相对上一组新增参数 | 变化 |
|---|---|---|
| 原版 | 无 | R96 硬件光追 |
| 单板 | `-FarmPlateGrid -FarmReceiverPlate` | 灯下底板与受光区上方的底板 |
| 连续架面 | `-FarmSpanGrid` | 同架同层且首尾吻合的两米底板共用一组边界，保留外沿余量。按实际发光矩形预计算遮挡边界并复用 GPU 表 |
| 跨架 | `-FarmCrossGrid` | 对完整等距的多排货架，再检查中间各层。核对每个格位都有底板，缺格或间距不等时沿用上一组 |

初始化时列出单管、合并灯组和顶灯。灯池会随视点回收组件，因而按世界位置、方向和半尺寸匹配当前发光面。无法匹配就保留该灯。只处理已验证的静态实心板及前向网格的 MegaLights 后缀。每帧仍用原灯权重、四个直射样本、动态阴影和原世界光源表。距离、朝向或遮挡不确定的组合继续参与原采样。

独立诊断轮叠加 `-FarmSpanAudit`，仅计数，禁止写回候选索引与表头。开发版日志中 `FarmPlateGrid` 的 decks、emitters、levels 在完整富阳跨架组为 36、3665、6。分别汇总 `FarmPlateCounts` 和 `FarmPixelCounts` 的 rejected / candidates。前者按网格引用计，后者按深度缓冲中对应的像素数加权，均非实际射线数量。回读异步抽样可能含预热，禁止用诊断轮估算帧率收益。

### 静态植株与灯路传输试验

只在本地 Win64 硬件光追计时模式启用。沿用上节的富阳最高档参数，先保留原版作对照。下面两条路线都保留硬件反射，替换 Lumen 漫反射。混合照明和原硬件光追分别报告。

- 保留实时直射用 `-FarmBounceCache -FarmCanopyReturn`。
- 整套混合照明用 `-FarmCircuitCache -FarmLineEnergy -FarmLeafBeam`。灯带直射和动态投影走展示端着色器。
- 两组都加 `-FarmStaticAO -FarmFloorReturn -FarmUpChroma -FarmShadowRegions -FarmRestDepth -FarmLedgeBounds` 复现旧版混合基准。开六向回光后不再使用旧回光亮度曲线与颜色补偿。

|依次追加|试验内容|
|---|---|
|`-FarmMeshTransport`|从展示端布置计划读取实际静止植株，应用叶片姿态和花果筛选。用第一档三角网格替换均匀消光体。|
|`-FarmFluxTransport`|保留每路的反射路径能量和正负三轴入射余弦。按像素法线和漫反射色求回光。|
|`-FarmSurfaceDirect`|仅整套混合照明。对地面和四周墙面按灯具矩形做八点积分，查表替换固定漫反射直射项。高光继续实时计算。无人机和形变植株作用范围内恢复实时直接光计算。|
|`-FarmAllCircuits`|两组均可用。按各受光单元的有效灯路存储，不再只保留最大的十二项。仅在调光或初次载入时将系数乘以实时功率。|
|`-FarmFlightShadow`|仅保留实时直射且启用六向回光和 `-FarmCanopyReturn` 时有效。省去旧回光用的植株投影，保留动态机身、旋翼投影与 MegaLights 光追阴影。|

`-FarmBounces=1` 至 `4` 控制漫反射次数，默认 2。`-FarmPathScale=1` 至 `8` 控制每段灯的路径数倍率，默认 1。复测用不同批号、相同的测试 `-UserDir`，通过 `FarmTransfer bake` 和 `hit` 核对首次生成与复用。测量时按完整组跑一次，再逐项停用对比。布局、几何、花果、植株和求解参数参与缓存键，功率与相机不参与。

体积网格、六向插值、标量反射率和有限采样都有误差。植株静态解不随每帧形变更新，实时投影不能完全补偿间接光变化。固定直射试验仅覆盖室内地面和墙板，不覆盖所有货架和植株。子项仍有可见画质差异，未用于日常入口。

### 生成独立包

在 HZ 仓库根目录运行下列命令。批次目录需要先按[场地说明](full-site.md)备好场地、样板、装配和录像。每次使用未占用的运行名。Windows 展示包默认使用 Shipping。需要开发日志时将 `-WinShipping` 换成 `-WinDevelopment`，此时 UE Trace 会监听 TCP 端口，可能触发防火墙提示。

```powershell
$runs = 'F:\UE\Benchmarks\Task10\MyBatch'
$run = '.\visual_simulation\ue\StrawberrySim\Source\run.ps1'
& $run -Runs $runs -Name viewer01 -Package Win64 -WinShipping -Options @('-Sample','-Explore','-Sites')
Get-FileHash -Algorithm SHA256 "$runs\viewer01\Win64.tar"
```

从新目录的两个模式入口分别检查启动、应用、调光、重启、载入和退出。正式实显用已登录的 Windows 桌面。记录 `explore-cvars.csv`、`explore-views.csv`、`benchmark.csv` 和同一 PID 的 PresentMon 数据。编译期关闭详细日志的 Shipping 包可配合同一渲染源码的 Development 包做逐帧 GPU 核验，两个版本各自注明路径和构建记录。
