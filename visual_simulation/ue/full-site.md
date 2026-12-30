# 两厂全场与本地回放

## 从独立包开始

解包保留整个 Windows 目录。双击 `Explore.cmd`，从「场景」选富阳全厂、建德全厂或富阳六米样板段。全厂模板采用 6 排架、5 廊、6 层。富阳每廊 30 m、净宽 1.00 m，建德每廊 40 m、净宽 0.90 m。初始层距 0.50 m。尺寸、灯位、房间边界是参考布局的估计值，布局文件的 sources 列出来源。

全场版 Windows 目录另有两个可选入口。它们都使用同一份独立包。

- `Fuyang.cmd` 直接带 04 进入富阳第三廊对照机位，按原速显示本地记录。首次进入使用全厂默认照明、最高画质的 1920×1080 窗口，保留布局内的默认株距和长势。按 F3 返回自由探索起点。需要 2160×3840 原图时采用下文的离屏流程。此入口跳过读取用户的显示设置，普通入口仍按原设置打开。
- `ExploreFast.cmd` 从菜单启动，本进程每帧更新的间接光缓存探针预算设为 32。快速转头或刚切换灯路时，间接光可能需要更多帧稳定。想恢复原预算，退出后打开 `Explore.cmd`。此入口不改分辨率、阴影采样数或科研相机。

- 本地全厂的「自动巡检」沿独立平视路线穿过五廊，进度条显示参观时间。停机等待不会阻塞参观。机体有匹配记录时继续按原状态顺序回放，无记录时停在起降区。按 F2 切换自由、跟随、巡检和环绕。切至跟随或环绕会回到机体视角和记录时间。空格暂停，再按恢复。参观结束后按空格从参观入口继续，重放操作可同时回到记录起点。自由镜头只供查看，不能作为飞行净空判据。
- 从「场景」直接选标准富阳全厂，进入「自由视角」。按 F3 依次到第一廊、第三廊，再按一次返回原位，期间可自由移动。两个机位高 1.44 m，对焦 2.55 m、光圈 f/9，按画幅保持相同垂直视角。切换 F2 退出取景。对照满灯实拍时，请在画质页选最高画质，并在灯光页将全厂灯组调至全开。F3 本身不改这些设置，也不会暂停机体回放。自定义地图、外部观察和样板段不可用。
- 本地全场有配套记录时，跟随、环绕和自由视角可按 R 切换回放速度，F1 查看当前模式。默认逐帧模式每次显示最多推进一条记录，显卡慢时会慢放。用 `Explore.cmd -ExploreRealtime` 直接进入原速模式。原速播放按经过时间选择最近一条已到期的完整记录，显示帧不足时略过中间画面。暂停和菜单时间不累计。
- 本地原速播放在相邻记录间按同一时间比例显示机身、云台和跟拍视角。灯具和投影跟随机体组件，植株、转速和旋翼相位仍取完整记录。遇到时间断点、无下一帧或镜头路径受阻时保持整帧。切回逐帧可逐条检查原始状态。六米样板、独立漫游、装配预览、离线出片、外部观察和科研曝光保持原有取样方式。
- 「场景设置」从模板建立副本。默认富阳每米 5 株、长势 0.5。只调展示长势或滴水、走线、蜜蜂与花瓣时保持原有器官绑定。改变株距、几何或实验参数后，需要重建同一布局版本的原生数据和回放。选择模板直接应用可保留原始 ID 与修订号。
- 「外部观察」只连接 `127.0.0.1:18785`。使用配套的布局和器官表。接收 9B 观察流并显示源时间、廊号、连接与暂停状态。断开时保持最后的画面，自动等待重连，不回退到样板。不提供飞行控制，科研采集由控制端独立管理。
- 「传感器与载荷」在本地副本中编辑。01 和 03 可查看下视与单云台，04 可查看下视和左右云台，另可增加独立实例。详见[操作说明](rig-editor.md)。预览画面与科研回包分开。
- UE 用户保存目录下的 `Explore.json`、`Layouts` 和 `Rigs` 分别保存设置、布局、装配。正常体验无需开发环境。保留旧包可随时返回旧程序，先另存用户方案。恢复显示时运行 `Explore.cmd -ExploreDefaults` 并应用设置。

## 画质和场地

富阳和建德全厂每廊两侧各六层补光灯默认 100%，顶灯默认 40%。恢复照明时回到加载时的各路亮度。六米样板保留原巡检照明。需要顶灯也全开时，在全厂灯光控制中选择全厂和全开，或用 `Explore.cmd -SiteFullLights` 进入全厂。

“最高画质”启用 100% 内部渲染和精细植被，在硬件光追模式还使用全分辨率反射和高档直接光采样。渲染模式、输出分辨率、顶灯和各层开度独立可调。长廊内的[植被细节与光栅诊断](raster.md)可分别查看远景细节和遮挡的影响。

- [site_art.py](site_art.py) 生成共用场地部件和地坪，[site_floor_fuyang.py](site_floor_fuyang.py) 提供富阳轨道与支脚细节。[site_marks.py](site_marks.py) 生成正式码字典。按[部件说明](site_art.md)在同一数据根建立 `site`。场景按布局实例化，近处保留管灯和叶片厚度。光线追踪和光栅化共用每簇的细节级别。
- 布局放在 `data/layouts`。已校验的原生器官表与记录放在 `data/fields`，装配放在 `data/rigs`。装包还要有 `data/fuyang/sample`、纹理以及两个附加机型。所有权和标定来自原生导出，缺失配套回放的布局只显示静态机体。
- 读取时先检查布局 ID、版本、生成器和场景哈希。展示播放器在后台建立按全局索引排列的姿态表，按需读取每卷局部偏移处的稀疏记录。低速和暂停时允许多个状态复用同一条记录。每次跳转重新选择对应卷并按需填充读取窗口，六米样板和实时观察仍沿用各自的数据链路。

## 构建独立包

在 HZ 仓库根目录用原生 PowerShell，将 `$runs` 指向已生成配套 `data` 的批次根目录。打包时会重新校验各场地，输出位于 `$runs\dist\$name\Windows`，发布前检查轮次目录内的 `cook.rc` 和 `package.rc` 均为 0。去掉 `-WinShipping` 可保留开发日志。Linux 使用 `-Package Linux -LinuxShipping`，只交游戏与构建日志，原生数据由运行端提供。

~~~powershell
$run = (Resolve-Path 'visual_simulation/ue/StrawberrySim/Source/run.ps1').Path
$runs = 'F:\UE\Benchmarks\Task9\Art-20261226-1331'
$name = 'site-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
& $run -Runs $runs -Name $name -Package Win64 -WinShipping -Options @('-Sample','-Explore','-Sites')
if ($LASTEXITCODE) { throw '打包失败' }
~~~

### Windows 场地包与分卷回放

以下命令在构建机的完整仓库里核验场地，输出到新目录，不启动 UE。构建时用已有的 [Env9 依赖](requirements-art.txt) 读取工程布局和装配。独立包运行时无需 Python、ROS 或 Ubuntu。

~~~powershell
$python = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$runs = 'F:\UE\Benchmarks\Task9\Art-20261226-1331'
$stage = Join-Path $runs ('site-check-' + (Get-Date -Format 'yyyyMMdd-HHmmssfff'))
& $python -B 'visual_simulation/ue/StrawberrySim/Source/site_data.py' "$runs\data" $stage
if ($LASTEXITCODE) { throw '场地包校验失败' }
& $python -B -m pytest -q -p no:cacheprovider 'tests/visual_simulation/test_ue_site_package.py'
~~~

[场地清单](../layouts/catalog.yaml) 同时控制工作台、ground_station 菜单以及允许发布的文件。构建机从 `data/layouts/<publish>.json` 读取模板。带 `source` 的条目可直接使用仓库内的 L1，无须在构建目录另存。若两份文件都存在，工程摘要必须相同。建德的发布文件名仍为 `jiande.json`，核验依据为[建德 04 r2](../layouts/jiande-04.json)，同名旧修订会被拒绝。打包自定义布局见[新增模板](../layouts/README.md#选图与新增模板)。

将各条目的绑定文件放在 `data/fields/<fields 中的名称>/` 下。保留 `layout.json`、`scene.json` 和 `organs.bin`。富阳与建德没有配套回放时可以只放这三个文件。`three-clean` 和 `three-04` 使用同一个清洁布局模板，按各自会话独立核账。旧包允许只含 `three-04`。

装配文件放在 `data/rigs/<机型>/camera_rig.json`。用项目 Python 的 `-m visual_simulation.camera_rig 04-fixed --save <目标文件>` 等命令生成完整装配。构建时比对展开后的 `rig_hash`。旧版完整编辑文件可继续使用。内置的增量声明必须先展开。独立包机库的 04 预设与历史航次的有效装配分别记录，科研曝光仍取自原航次。

同一套种植布局可能沿用不同版本的厂房。构建时按指定的 `mesh_version` 从 L1 重算工程几何，核对 `hall_hash` 和器官绑定。带 `run_id` 的记录逐卷、逐行核对航次、采集会话、装配、计划及几何身份。旧包缺少航次标识或器官、网格摘要时给出提示，仍核验可用字段。有冲突时不发布。

旧单卷可只放 replay.jsonl 和 replay.bin。新版单卷或多卷应另放原始 summary.json，按 volumes 顺序放齐 replay、replay-002、replay-003 等同名 .jsonl 和 .bin 文件。不要把旧版卷和新版卷混放。脚本从固定编号生成文件名，核对分卷帧数、局部帧号、全局起点、可选全局帧号、时间边界、稀疏数据长度、SHA-256、场地版本及会话。多次曝光可以引用完全相同的稀疏区间。科研曝光索引 frames.jsonl、图像和其他日志不随包分发。原始 summary.json 会保留索引文件的摘要。

成功后以 data/site-manifest.json 核对实际归档文件的大小和 SHA-256。fields 中记录每个场地的总帧数和分卷边界。校验失败时不会发布未验证的场地文件。重新运行请选择新输出目录，已有短样板数据会保留。

打开全场本地记录时，查看器在后台并行读取至多六卷索引，按原顺序核对卷间时刻、会话、装配和相机列表。加载过程中继续保留原场景，稀疏状态仍按需读取。用 `Explore.cmd -SerialReplayIndex` 可在同一版强制串行索引，配合 `-ExploreTiming` 比较 `index_begin` 到索引完成的耗时。`-RecordingAudit` 另做全量读取和跨卷回查，计时对比时不要混用。

## 可复验的观察画面

下例延续上述变量。测试使用独立输出目录，按轮次保存结果。加 `-Capture` 代替 `-Game $name` 可用本仓库编辑器复验。使用 `-ExploreCheck` 的离屏运行与前台桌面测试分开报告。

~~~powershell
$id = Get-Date -Format 'yyyyMMdd-HHmmss'
$site = @('-Explore','-ExploreDefaults','-ExploreCheck','-SiteCheck','-ForceRes','-ExploreTiming')
& $run -Runs $runs -Game $name -Name "ref-$id" -Options ($site + @(
    '-Site=fuyang','-Airframe=04','-SiteMaximum','-SiteFullLights','-ReferenceCheck',
    '-ResX=2160','-ResY=3840','-RefX=949.46','-RefZ=144','-SiteViews=1','-SiteSettle=30'))
$layout = "$runs\dist\$name\Windows\data\layouts\three-clean.json"
& $run -Runs $runs -Game $name -Name "record-$id" -Options ($site + @(
    "-LayoutFile=$layout",'-Airframe=04','-WalkCheck','-RecordingAudit','-SiteViews=6'))
~~~

地图的巡检方向支持正向、反向和机头朝东（`fixed_east`）。机头朝东只约定巡检腿的朝向，东端校准仍按入口方向。独立漫游沿行走方向观察，跟拍按绑定回放读取机体姿态。改动巡检方向后请重新核验计划、布局修订和对应回放。

参考镜头为独立观察相机，位置以 UE 厘米计，角度以度计。可覆盖 `RefY`、`RefPitch`、`RefYaw`、`RefRoll`、`RefFov`、`RefFocus`（厘米）和 `RefFStop`（展示光圈 1–32），逐视图沿 X 轴移动 `RefStep` 厘米。检查时使用固定水平视场，避免竖屏自动裁切。原始标定保持不变。`-RecordingAudit` 产生逐帧时间、条数和数据 CRC 的 `volumes.csv`，另含各卷交界的往返读取。可直接与单卷导出比对。

用 `-Explore -ExploreCheck -SiteCheck -AisleKeyCheck -Site=fuyang -Airframe=04 -ExploreDefaults -SiteMaximum -SiteFullLights -ExploreTiming -ExploreViewTrace -ForceRes -ResX=2160 -ResY=3840 -SiteSettle=30` 对照取景。该检查依次留存进入时的自由视角、F3 第一廊、F3 第三廊和再次返回的画面，走与按键相同的处理函数。它不验证操作系统的实体键盘输入。

### 独立包核对渲染比例和取样预算

计时轮次可加 `-ExploreTiming -ExploreViewTrace`。原有 `explore-events.csv` 继续记录游戏线程时刻、请求比例、动态分辨率开关和显存。新增 `explore-views.csv` 在渲染线程的不透明绘制之后记录实际视口宽高、投影矩阵的两项和 QPC 时刻。按相同时基对齐，注意视图可能比游戏线程晚一帧。它包含场景捕捉等额外视图，仅主画面测试应关闭多镜头预览。这个矩形是放大前的尺寸。它不能代表最终桌面显示率或插帧数。`explore-cvars.csv` 同步定期抽查缓存、灯网格、探针、反射等控制台变量，找不到的值写为 −1。表尾的 `light_count` 为已导入全场的电路数，`light_level`、`light_min` 和 `light_max` 分别为各路调光值的均值、最小值和最大值。调光值范围为 0 至 1，与照度单位无关。`plants_per_m` 和 `vigor` 来自当前布局。没有全场电路时数量为 0，其余五项为 −1。只在诊断开关开启时收集，结束时等待最后一次回调并写盘。退出时延应另用普通计时轮次。

启动查看器可用 `-ExploreProbeUpdates=32` 试验单帧辐射度缓存探针更新预算，允许范围 8 到 350。缓存方向分辨率和主探针间距维持原设定。在 `-ExploreTiming` 下可单独加 `-ExploreGrid32` 测试 32 格世界灯网格。若另传 `-LightDownsample=1`，计时轮次会在应用画质设置后显式改用该直接光采样档，允许值为 0、1 或 2。此时须以 `light_downsample` 列标注测量条件，不能计入原档的成绩。以上参数只对本次查看器进程生效，去掉参数后恢复，不保存到画质档。动态光遮挡、灯光变化后达到稳定的时间及显存都要另作对照。

Windows 独立包的 `-ExploreTiming` 另支持三项单独试验。`-ExploreSortTraceTiles` 对缓存射线的工作块排序，`-ExploreTraceGroup16` 将直接光射线压缩的线程组边长设成 16，`-ExploreAsyncLumen` 请求异步调度 Lumen。用 `-ExploreViewTrace` 读取 `sort_probe_tiles`、`trace_group`、`async_lumen` 等实际开关。开关读数不能证明 GPU 实际重叠执行。原版默认不启用这些试验。

全厂展示使用固定曝光 `-Exposure=-6.77`。`FarmProfile.cpp` 中富阳为 `-TopCd=1550 -RackCd=80`，建德为 `-TopCd=2150 -RackCd=72`。这些是按现场画面调整的渲染参数。顶灯沿廊道照亮地面、机身和伸出架外的叶片，灯罩限制横向溢光。架内主要靠各层 LED 补光。硬件光追使用矩形灯遮扉和 Lumen，光栅按相同开角和架沿位置估算遮挡。两类灯独立调光，保留原 65 路控制和六米样板设置。

复拍上面的标准全厂参考镜头时，固定机位和画质，将选项中的 `-SiteFullLights` 换成 `-Only=Top` 可只开顶灯，换成 `-Levels=1+1+1+1+1+1+1+1+1+1+1+1+0` 可只开补光灯。保留 `-SiteFullLights` 可复拍全开。三者每次只选一项。对照光栅时使用 `-FarmRaster -noraytracing`，硬件光追使用 `-FarmHardware`。

全场硬件光追将漫反射增益设为 1.16。`M_Plant` 在 Lumen 表面缓存和向顶棚回光的光线命中阶段，按亮度保留部分叶色，减少高茂盛度下的绿色反光。直接可见的叶色和六米样板保持原配色。

核对 R76 的全场硬件光追照明时，使用对应版本的程序和场地库。旧版富阳参数为 `-TopCd=130 -DiffuseBoost=1.52 -LeafReturnChroma=1`，建德为 `-DiffuseBoost=1.23 -LeafReturnChroma=1`。当前 `-LeafReturnChroma` 取值 0 至 1，默认 .12。重新生成材质和场地时同步更新 `M_Plant`、`M_Farm`、`site/scene.json`、`site/geometry.bin` 及场地清单。旧库没有备用叶姿时仍可加载。

## 从主视口导出连续画面

漫游使用 `-FarmFilm=tour`，只沿可通行的路径移动观察镜头。即使目录中有录制文件，机体也保持停放，导出表不借用飞行会话。离线跟拍、机侧移动镜头和环绕分别用 `follow`、`stroll`、`orbit`，需要同布局的 04 记录。外部实时会话不接受离线导出参数。

~~~powershell
$film = $site + @('-Site=fuyang','-Airframe=04','-FilmField=fuyang','-FilmFPS=30','-FilmSettle=24')
& $run -Runs $runs -Game $name -Name "tour-$id" -Options ($film + '-FarmFilm=tour')
$record = Get-Content "$runs/dist/$name/Windows/data/fields/fuyang/summary.json" -Raw | ConvertFrom-Json
& $run -Runs $runs -Game $name -Name "follow-$id" -Options ($film + @(
    '-FarmFilm=follow',"-FilmSession=$($record.session_id)",'-FilmStart=0','-FilmEnd=599'))
~~~

性能复跑可在上述离线命令后附加 `-FilmBench`。保持观察路线、时间步、预热和输出尺寸，禁用主画面读回、PNG 压缩及保存。检查 `film-bench.csv` 的空文件名列与相机姿态，勿把计时输出当作影片。开发构建可再附加 `-FarmTiming` 采集每帧的 `passes.csv`，或在另一轮附加 `-FarmPassTree=90` 记录输出编号 90 对应的 GPU 工作树。两种采样分开执行。用 `-ExploreTiming -ExploreWarmupTrace` 另外追踪预热帧。

正常录制时检查 `explore-check.txt`、`film.csv`、`observer.csv` 和从 0 递增的 `main_*.png`。出现 `film.partial.csv` 表示导出未完成。首尾索引均包含在内，漫游按相机帧编号，跟拍按跨卷连续的状态编号。缺省按源时间取最近状态，首尾锁定。只有观察相机可在相邻状态间平滑，机体、桨相位、稀疏器官和原始曝光均按所选源状态读取。显式 `-FilmStride=1` 可导出范围中每个原始状态，按 `source_s` 编码可变帧率视频才能保留源时间。导出速度不代表实际显示帧率。桌面计时使用已登录会话中的 `-Window -Measure` 和 `-DesktopTrace`，保持应用前台可见。
