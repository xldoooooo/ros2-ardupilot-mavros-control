# 两厂全场与本地回放

## 从独立包开始

解包保留整个 Windows 目录。双击 `Explore.cmd`，从「场景」选富阳全厂、建德全厂或富阳六米样板段。全厂模板采用 6 排架、5 廊、6 层。富阳每廊 30 m、净宽 1.00 m，建德每廊 40 m、净宽 0.90 m。初始层距 0.50 m。尺寸、灯位、房间边界是参考布局的估计值，布局文件的 sources 列出来源。

- 本地全厂的「自动巡检」沿独立平视路线穿过五廊，进度条显示参观时间。停机等待不会阻塞参观。机体有匹配记录时继续按原状态顺序回放，无记录时停在起降区。按 F2 切换自由、跟随、巡检和环绕。切至跟随或环绕会回到机体视角和记录时间。空格暂停，再按恢复。参观结束后按空格从参观入口继续，重放操作可同时回到记录起点。自由镜头只供查看，不能作为飞行净空判据。
- 「场景设置」从模板建立副本。默认富阳每米 5 株、长势 0.5。只调展示长势或滴水、走线、蜜蜂与花瓣时保持原有器官绑定。改变株距、几何或实验参数后，需要重建同一布局版本的原生数据和回放。选择模板直接应用可保留原始 ID 与修订号。
- 「外部观察」只连接 `127.0.0.1:18785`。使用配套的布局和器官表。接收 9B 观察流并显示源时间、廊号、连接与暂停状态。断开时保持最后的画面，自动等待重连，不回退到样板。不提供飞行控制，科研采集由控制端独立管理。
- 「传感器与载荷」在本地副本中编辑。01 和 03 可查看下视与单云台，04 可查看下视和左右云台，另可增加独立实例。详见[操作说明](rig-editor.md)。预览画面与科研回包分开。
- UE 用户保存目录下的 `Explore.json`、`Layouts` 和 `Rigs` 分别保存设置、布局、装配。正常体验无需开发环境。保留旧包可随时返回旧程序，先另存用户方案。恢复显示时运行 `Explore.cmd -ExploreDefaults` 并应用设置。

## 画质和场地

“巡检原画”保留六米段的 Service 画面。全场使用适配大场景的展示照明。“最高画质”启用 100% 内部渲染、全分辨率反射、硬件光追、精细植被和高档直接光采样。输出分辨率、顶灯和各层开度独立可调。需要全开对照时在全厂灯光控制中选择全厂和全开，或者使用 `Explore.cmd -SiteMaximum -SiteFullLights` 后进入全厂。此档用于检查画面，帧时间取决于视角和硬件。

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

以下命令只核验场地，输出到新目录，不启动 UE。

~~~powershell
$python = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$runs = 'F:\UE\Benchmarks\Task9\Art-20261226-1331'
$stage = Join-Path $runs ('site-check-' + (Get-Date -Format 'yyyyMMdd-HHmmssfff'))
& $python -B 'visual_simulation/ue/StrawberrySim/Source/site_data.py' "$runs\data" $stage
if ($LASTEXITCODE) { throw '场地包校验失败' }
& $python -B -m pytest -q -p no:cacheprovider 'tests/visual_simulation/test_ue_site_package.py'
~~~

将场地绑定文件放在 data/fields/场地名/ 下。保留 layout.json、scene.json 和 organs.bin。富阳与建德没有配套回放时可以只放这三个文件。场地白名单含 fuyang、jiande、two、three-04、three-occluded 和可选的 three-clean。three-04 使用 three-clean 布局模板，保留各自的会话。

旧单卷可只放 replay.jsonl 和 replay.bin。新版单卷或多卷应另放原始 summary.json，按 volumes 顺序放齐 replay、replay-002、replay-003 等同名 .jsonl 和 .bin 文件。不要把旧版卷和新版卷混放。脚本从固定编号生成文件名，核对分卷帧数、局部帧号、全局起点、可选全局帧号、时间边界、稀疏数据长度、SHA-256、场地版本及会话。多次曝光可以引用完全相同的稀疏区间。科研曝光索引 frames.jsonl、图像和其他日志不随包分发。原始 summary.json 会保留索引文件的摘要。

成功后以 data/site-manifest.json 核对实际归档文件的大小和 SHA-256。fields 中记录每个场地的总帧数和分卷边界。校验失败时不会发布未验证的场地文件。重新运行请选择新输出目录，已有短样板数据会保留。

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
