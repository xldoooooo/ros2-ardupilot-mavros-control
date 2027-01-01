# UE 5.9 草莓工厂

[StrawberrySim](StrawberrySim/StrawberrySim.uproject) 从 GLB 和物理状态构建富阳、建德两个六层厂房。UE 负责场景展示和按装配实例成像。Qt、EGL、OpenCV、无显示实验和机载程序继续独立运行。

地面站用户见[数字孪生操作与 Shipping 安装](../../docs/digital-twin-usage.md)。`-DigitalTwin` 复用[状态流](bridge.md)和原生几何，窗口和 `-Research` 离屏采集各有进程。杭州端双击同一次打包生成的 `Twin.cmd` 连接地面站的只读隧道。

![富阳厂房，UE 实时渲染](preview.jpg)

构建、录制和交接的磁盘预算见[容量预检](../storage.md)。Windows 运行器传入 `-Preflight` 只查容量，不创建输出或启动 UE。

## 两厂全场与独立运行

将整套 Windows 包放到可写目录，双击 `Explore.cmd`。在“场景”中选择富阳全厂、建德全厂、六米样板或无人机实验室。随包的全场版提供场景编辑、装配预览和本地回放。运行时无需 UE 编辑器、Python 或仿真服务。选择“外部观察”才会等待本机只读状态源。

Windows 展示端启动时随机播放一段《莓境》封面。双击 `ExploreSlideshow.cmd` 可将五段打乱顺序各播一次，再进入菜单。引擎就绪后可按键或点击跳过。也可以给 `Explore.cmd` 传入 `-CoverMode=Random`（默认）、`-CoverMode=Slideshow`、`-CoverMode=Auto`（仅加载期间轮播）或 `-CoverMode=Off`。无人值守、离屏、图形模式恢复及科研采集不播封面。

打包前把交接媒体包解到 `StrawberrySim` 项目目录，确保 `Content/Movies/Covers` 内有 Noir、Harvest、Fuyang、Detail、Flight03 五个静音 H.264 MP4。各片为 3840×2160、60 fps，片头和片尾各用 33 帧从黑场淡入、淡出至黑场，任意顺序均可衔接。打包时 UE 自动暂存影片，缺少的片段会跳过。打开同目录的 `index.html` 可独立预览，左右键切换，空格暂停，F 全屏。

`run.ps1` 的 Win64 展示包（`-Options` 含 `-Explore`）默认用 Shipping，避免本地预览开启 UE Trace 的远程控制监听。需要开发日志时显式传 `-WinDevelopment`，与 `-WinShipping` 互斥。UE 5.9 Development 即使带 `-NoTrace` 也可能监听 TCP 1985 或备用端口，产生 Windows 防火墙提示。日常本地展示无需为它放行。

使用带渲染选项的独立包时，`ExploreRaster.cmd` 选择实时光栅，`ExploreHardware.cmd` 选择常规硬件光追。带 Nanite 植株的包可用 `ExploreFastRT.cmd` 启动高帧率光追。富阳内置整厂使用灯路缓存、动态投影和硬件光追反射，其他场景沿用常规光追。也可在图形设置中切换渲染模式并按提示重启。

灯路编辑、首次计算和缓存恢复见[照明说明](raster.md)。桌面帧率按[实显路线](raster-metrics.md)单独测量。科研相机仍由实验配置指定装配、曝光与成像程序。多廊科研回放可离线[检查架底反射](bake.md#多廊原生回放的反射诊断)。

- 在“设置 → 场景设置”里查看俯视图、调整栽培架、作物和标记。“新建与示例”提供两厂及小型示例。编辑与保存作用于副本，应用时重新校验布局。
- 在“设置 → 场景设置 → 作物”调整全厂草莓的结果率、开花率、成熟度和老枯叶比例。可点加减号或直接输入百分数，选“应用与预览”查看。“花果与老叶 → 恢复默认”只重置这四项。花果和成熟度以 50% 为标准，老枯叶默认取下部内侧候选叶的 15%。这些参数只用于本地展示，[分布与参数范围](site_art.md#草莓展示参数)详见部件库说明。
- 在“飞行器 → 传感器与载荷”里调整镜头和支架。详见[装配与预览](rig-editor.md)。
- 富阳和建德全厂默认补光灯 100%、顶灯 40%。需要把顶灯也调至 100% 时，在“灯光控制”中选择全厂、全开。画质和输出分辨率单独设置。默认富阳每米 5 株，长势 0.5，画质预设不会改株距或长势。
- 参见[全场数据、分卷回放与复验](full-site.md)、[展示模型库](site_art.md)、[作物](crops.md)及[字体子集](menu_fonts.md)。

## 无人机实验室

![实验室飞行区](StrawberrySim/Content/Explore/lab.jpg)

从“场景 → 无人机实验室”进入自由探索或自动巡检。Windows 包也可以双击 `Lab.cmd` 以实时光栅直接进入。默认 03 机沿软垫区起飞、前进、转向、返程和降落，约 30 秒。空格暂停或在结束后重播，F2 切镜头，F3 依次看水冷主机、电脑工作区、池区、全景、维修台、斜墙三联控制台、窗外和飞行区。自由视角操作同下表。

Esc → 场景设置可以移除或恢复 12 组设备。水池、黑色航空箱、四组货架分别独立，移除后保留原位软垫。移除工作区会带走主机，单独恢复主机时也会放回工作区。布局自动保存在游戏 Saved 下的 `LabLayout.txt`，可随时恢复默认。

场景按约 18 × 8 × 2.9 m 建模，控制台沿约 45° 的斜墙放置。16 台动捕、八楼窗外街区、斜墙尺寸和设备位置是视觉近似。水冷屏按 VK 仪表盘布局绘制模拟值。航线为本地展示，不连接飞控、动捕或实机，不作净空或传感器验证。

开发入口见[实验室说明](lab.md)。

## 富阳六米样板独立运行

交互版在 Windows 目录双击 `Explore.cmd`，选择“快速开始”，或通过“场景 → 富阳 · 六米样板段”选择自由探索、自动巡检。首次进入三维场景要载入网格和 DX12 管线。返回主页后，“继续体验”保留当前进度、相机和暂停状态，退出后保留已应用的图形设置以及另存的布局和装配方案。

| 操作 | 按键 |
| --- | --- |
| 自由视角移动、转向 | WASD、鼠标。Q 下降，E 上升，Shift 加速，滚轮调速 |
| 暂停、继续、末帧重播 | 空格。暂停时可继续移动自由相机 |
| 状态和摄影 | F1 查看回放、相机、平滑 FPS、帧时间和最近 90 帧的 P95，F2 依次切换自由、跟随、自动巡检、环绕 |
| 飞行器 → 三维预览 | 拖动机体旋转，方向键微调，滚轮缩放。可自动旋转、复位，Esc 返回机库 |
| 场景菜单 | Esc 打开或关闭。进入菜单时自动冻结回放，关闭时保持此前的暂停选择 |
| 菜单操作 | 单击或 Tab、方向键和 Enter。左右箭头或滚轮调数值，右键或 Esc 返回 |

在“飞行器”选卡片即选中该机型并打开三维预览。首次启动交互版默认 03，可用 `Explore.cmd -Airframe=01` 或 `-Airframe=04` 预选。换机时按 Esc 返回主菜单，选择机型，再回主页点“继续体验”，保留回放帧和暂停状态。“选择仿真模式”会从头开始。

| 型号 | 外观与视角 |
| --- | --- |
| 01 | 原样板的侧置单云台、原护框、数传和电池接头。原回放命令默认使用此机型 |
| 03 | [ODIN1](https://www.manifoldtech.cn/products/odin1/) 前窗、顶置单云台、直斜撑和弯折护框、封闭电池尾盖、充电座、圆形开关及两根无线网卡天线 |
| 04 | 以 03 为基础，增加对称朝外的第二云台，移除两根外露天线 |

03、04 是按实拍估计安装尺寸的外观模型。机型选择不改变碰撞体、动力学和科研相机的标定。配套 04 方案将 gimbal2 和 gimbal 分别绑定到 gimbal_left 和 gimbal_right，另有独立下视 down。新版回放优先采用源关节姿态。传统样板缺少独立关节记录时仍使用原补偿。

在三维预览中将 03 或 04 转到右侧，可以看到尾部、飞控和机载计算机的蓝色常亮灯。尾部绿灯按展示时间每秒亮 0.2 秒。灯光仅用于外观展示，与设备状态无关。俯视可见顶部 X 形接头的四个插槽和嵌入的碳条。

“巡检原画”沿用六米 Service 的照明、探针限制和原生比例。全厂使用单独的展示照明参数。“最高画质”使用全分辨率反射和精细植被。“均衡”和“流畅”降低内部分辨率及直接光采样密度。Lumen 硬件光追开关只影响 Lumen，植物灯继续使用 MegaLights。图形质量、显示与性能、镜头效果可分别调整。“显示帧率与帧时间”可在关闭 HUD 时保留右上角读数。P95 表示最近至多 90 个场景帧中 95% 的耗时不超过该值，统计排除加载和菜单。

应用显示模式或分辨率变更时有 15 秒确认时间。按 Esc、点“还原”或倒计时结束都会退回之前的显示设置，其他改动仍在草稿中。无边框全屏跟随桌面。确认应用后写入 UE 用户保存目录中的 `Explore.json`。显示异常时运行 `Explore.cmd -ExploreDefaults`，进入设置后应用默认值。

“场景菜单 → 灯光控制”可拖动左右各六层及顶灯的滑块，步长 1%，左右箭头或滚轮每次 5%。巡检档保留通道分区调光。将任一路拉到 100% 时，该路从通道首端到末端都达到满功率。“全开”同时开启 13 路，“恢复巡检照明”还原加载时的亮度。照明只在当前会话生效。自由相机有样板边界，可穿过局部模型，不能用于检验飞行净空。

锁定的卡片可点开说明。手动驾驶、高级环境和物理设置仍为预留入口。展示程序不会启动求解器或连接飞控。

在 Windows 解包后保留整个 `Windows` 目录。双击 `PlaySample.cmd`，按 1920 × 1080 播放 661 帧眼高巡检。双击 `Show.cmd` 可换固定视角、灯光或交互档。`Alt+F4` 关闭当前画面。首次启动需要载入网格并建立 DX12 管线，回放按源时间限速，低于 60 FPS 时耗时会超过 11 秒。

样板读取包内 `data/fuyang/sample`、上一层的纹理和 `samples/demo.jsonl`、`samples/demo.bin`，无需整厂数据或编辑器。保留原生科研模式的独立入口。仅带 `-Sample -Explore` 的旧样板包只含六米段，另加 `-Sites` 才将全场展示库和配套数据一并归档。

## 从六米样板开始

在 Ubuntu 仓库根目录使用[项目仿真环境](../README.md)。[prepare.sh](prepare.sh) 安装 SciPy、EmbreeX，编译原植株求解器，导出渲染资产。样板生成富阳 x=4～10 m 双侧六层与三套可替换机体，厂房端门移至截面外。仍使用整厂的器官编号、坐标原点和回放文件。外部资产来源及尺寸见[扫描材质清单](scans/README.md)。

```bash
p=.venv/bin/python
data="$PWD/visual_simulation/local/ue-farm"
out="$PWD/visual_simulation/local/ue-runs"
samples="$PWD/agent/codex/task8-hz-de258a5/Task8/samples"
bash visual_simulation/ue/prepare.sh "$data" sample
```

已有样板只需更新机体时运行 `$p -m visual_simulation.ue.export --airframes --output "$data"`，只写 `fuyang/aircraft/{03,04}/`。01 仍由原样板的 `sample/scene.json` 和 `sample/geometry.bin` 提供。

03、04 的指示灯位置由 [airframe03.py](airframe03.py) 生成。UV3.y 的 14、15 分别标识蓝、绿灯罩，UV3.x 为 1 的端面中心是点光源安装点。[FarmIndicator.cpp](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmIndicator.cpp) 控制光强和照射范围。[Light.ush](StrawberrySim/Plugins/Strawberry/Shaders/Light.ush) 控制灯罩亮度。修改闪烁周期时同步调整两处，修改着色器后用 `run.ps1 -Runs $runs -Name "led-$id" -Materials -Options @('-FixtureMaterials')` 重建 M_Farm。旧版程序需重新打包才能照亮周围的机身。

样板完成后运行 `bash visual_simulation/ue/prepare.sh "$data" full`，生成两地的 `detail/`、科研原生网格、静态遮蔽和两档隔离实验计划。只需原生数据可单独运行 `$p -m visual_simulation.ue.export --farm fuyang --output "$data"`。旧版数据缺少灯具表和距离分级，需要重新生成。引擎、私人实拍和回放资料包均不入库。`demo` 和 `flight` 各包含一对 JSONL、BIN，均为富阳。没有资料包时用[实时状态流](bridge.md)从求解器产生两地演示。

## HZ 原生 Windows 开发

HZ 上的 Git 仓库位于 `F:\UE\Workspace\ros2-ardupilot-sitl-hardware`。使用 UE 5.9、MSVC 14.50.35737、Windows SDK 10.0.26100 和独立的 64 位 CPython 3.12 环境。只读回放在 `F:\UE\Task8\samples`，Blender 可用 `D:\Blender\blender.exe` 直接调用。生成美术数据无需 ROS、WSL 或本机求解器。

从仓库根目录打开 PowerShell。首次配置时，用实际的 Python 3.12 执行 `python -m venv F:\UE\Workspace\Env9`，然后用该环境的 `Scripts\python.exe -m pip install --only-binary=:all: -r visual_simulation\ue\requirements-art.txt`。已经配好的环境无需重建。检查 `python` 是否指向实际解释器，WindowsApps 可能只是启动别名。

```powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$id = Get-Date -Format 'yyyyMMdd-HHmmss'
$runs = "F:\UE\Benchmarks\Task9\Art-$id"
$run = (Resolve-Path '.\visual_simulation\ue\StrawberrySim\Source\run.ps1').Path
& .\visual_simulation\ue\prepare-art.ps1 -Site sample -Output "$runs\data" -Python $py
& $run -Runs $runs -Name "editor-$id" -Capture -Options @('-Sample','-FarmProfile=Service','-Shots=uplook+tubes+walk','-Warmup=84','-Settle=48','-ForceRes')
& $run -Runs $runs -Name "win-$id" -Package Win64 -Options @('-Sample','-Explore')
& $run -Runs $runs -Name "tour-$id" -Game "win-$id" -Options @('-Explore','-ExploreCheck','-ForceRes')
```

[prepare-art.ps1](prepare-art.ps1) 的 `sample` 生成富阳六米段、三机型和分层回光。`-Site fuyang` 或 `-Site jiande` 只处理指定场地，生成原生数据、detail 展示网格、回光和静态烘焙。仿真计划和回放由 Ubuntu 管理。跨平台浮点计算可能引入小量差异，核对网格索引、器官顺序和灯表后，以实际交付包的摘要识别数据版本。

[run.ps1](StrawberrySim/Source/run.ps1) 用 `-Runs` 指定独立的 data、轮次和 dist 根目录。运行名不能重复，逐条检查退出码。窗口脚本引用打包时的工程和输出根，样板 `Explore.cmd` 仍自带运行数据。巡游成功需要 `render.rc` 为 0 且 `render.log` 有 `ExploreCheck passed`。Linux 包使用 `& $run -Runs $runs -Name "linux-$id" -Package Linux`，只交游戏运行库，另配科研原生数据。

### 双机交件

代码按提交和基线 SHA 交接。双机独立开发时可先用 `git bundle create` 交增量，核对 `git bundle verify` 和差异后由 Ubuntu 统一推送。大文件连同场地、数据层、源版本和 SHA-256 交给对端。Ubuntu 侧 [exchange.py](exchange.py) 复用 [hz.py](hz.py) 的有线预检，仅按文件名传送。两边均按发送方使用 `from-ubuntu` 和 `from-hz` 子目录。

| 选择 | Ubuntu 根目录 | HZ 根目录 |
| --- | --- | --- |
| 历史命令，省略任务号 | `visual_simulation/local/ue-exchange` | `F:\UE\Exchange\Task9` |
| `--task 10` 或 Python 的 `transfer(..., task=10)` | `visual_simulation/local/ue-exchange/Task10` | `F:\UE\Exchange\Task10` |

显式任务号为无前导零的十进制正整数，两端均使用对应的 `Task<任务号>` 目录，不跨目录查找同名文件。

```bash
# 先在发送方对应子目录放好具名交付件，示例文件名换成实际批次。
.venv/bin/python -m visual_simulation.ue.exchange push b-fuyang-802.tar
.venv/bin/python -m visual_simulation.ue.exchange pull a-linux-abc1234.tar
.venv/bin/python -m visual_simulation.ue.exchange push --task 10 t10-fuyang-001.tar
```

文件名使用小写字母、数字、短横线或下划线，扩展名为 tar、zip、bundle、json 或 md。接收端校验完才发布。内容相同则跳过，有差异则换批次，命令不解包、不合入、不跨机器同步工作树。

## Ubuntu 远程驱动 HZ

旧运行器使用独立副本 `F:\UE\Projects\StrawberrySim` 和默认输出 `F:\UE\Benchmarks\Task8`。除 `--get` 外，运行前可能同步该副本，包括 `--game`。不要将它指向 HZ 的开发仓库。运行前先协调显卡使用时段，检查双端文件差异。

```bash
run_farm_hz() { "$p" -m visual_simulation.ue.hz --output "$out" "$@"; }
id=$(date +%Y%m%d-%H%M%S)
light=(-Temporal -Mega -Bounce -FloorOcclusion -BedOcclusion -Overlap)
show=(-Detail "${light[@]}" -Realtime)
peak=("${light[@]}" -LumenReflections -HitLighting -ResX=3840 -ResY=2160 -ForceRes)
run_farm_hz --run "build-$id" --data "$data" --build
# 交互版带图形菜单，同时保留 PlaySample.cmd。验收走独立包自己的 data 和 samples。
run_farm_hz --run "explore-$id" --package Win64 -- -Sample -Explore
run_farm_hz --run "tour-$id" --game "explore-$id" -- -Explore -ExploreCheck -NoScreenMessages -ForceRes
# 对照自由视角仰视、斜看灯管和人眼高度。移除 -Levels 可复拍默认巡检档。
run_farm_hz --run "tubes-$id" --game "explore-$id" -- -Sample -FarmProfile=Service \
  -Shots=uplook+tubes+walk -Levels=1+1+1+1+1+1+1+1+1+1+1+1+1 -Warmup=84 -Settle=48 -ForceRes
# 仅在三维机库拍摄各机体的相同角度，无需加载厂房。
run_farm_hz --run "hangar-$id" --game "explore-$id" -- -Explore -ExploreCheck -HangarCheck -NoScreenMessages -ForceRes
# 以下为原回放包和基准测试。
run_farm_hz --run "sample-$id" --package Win64 -- -Sample
run_farm_hz --run "check-$id" --game "sample-$id" --measure -- -Sample -Farm=fuyang \
  -FarmProfile=Service -View=stroll -FarmReplay=demo -Paced -Warmup=90 -SaveEvery=73 \
  -TraceLOD -DesktopTrace -NoScreenMessages -ForceRes
run_farm_hz --run "bay-$id" --capture -- -Sample "${light[@]}" -Warmup=50 \
  -Shots=canopy+berries+drone+aisle+truss+wind+lens+lights+skin+portrait+harvest+blossom+calyx+diodes
run_farm_hz --run "lights-$id" --capture -- -Sample "${light[@]}" -LightTest -View=lights -Warmup=58
```

[hz.py](hz.py) 固定经 enp5s0 直连并核对主机密钥和两端地址。同步工程和数据前按本机、远端、上次共同 SHA-256 判断变更。保存本机的 `StrawberrySim/Saved` 同步记录，双端冲突先人工合并。远端独有文件会保留。修改 [Shader](StrawberrySim/Plugins/Strawberry/Shaders) 或 [材质图](StrawberrySim/Content/Python/farm_material.py) 后，单独执行 `run_farm_hz --run "mat-$id" --materials` 生成并回收六个材质。只更新机型光学材质可在命令末尾加 `-- -AircraftMaterials`，只更新灯具所在的 `M_Farm` 可加 `-- -FixtureMaterials`。已保存的 uasset 可以直接使用。

HZ 本地修改作物或旋翼材质时，可只重建涉及的材质图。各次运行使用单独轮次名，在项目根目录执行。先按上文定义 `$run` 和本批次的 `$runs`。

~~~powershell
& $run -Runs $runs -Name "crop-mat-$id" -Materials -Options @('-CropMaterials')
& $run -Runs $runs -Name "fixture-mat-$id" -Materials -Options @('-FixtureMaterials')
& $run -Runs $runs -Name "shutter-mat-$id" -Materials -Options @('-ShutterMaterial')
~~~

作物命令同时生成 `M_Plant`、`M_Berry` 和各自的 `Still` 静止材质，四个资源须一起更新。设备命令生成 `M_Farm`，末条生成 `M_Shutter`。只有展示模式预置桨盘并开启前层漫反射，科研输出不使用该桨盘。

[run.ps1](StrawberrySim/Source/run.ps1) 增量编译 Editor，默认在真实 DX12 设备上离屏渲染，后台启动时隐藏命令行窗口。查看各轮目录中的 `render-stdout.log` 和 `render-stderr.log` 可跟踪输出。仅实显测试加 `-Window`，此时保留游戏窗口。核对 `render.rc`、`render.log` 中的适配器和 LogFarm、`options.txt`、`frames.csv` 以及原图。连接中断后可用 `run_farm_hz --get --run "bay-$id"` 取回已完成轮次。上传全厂数据后重跑下列命令。

```bash
run_farm_hz --data "$data" --run "hover-$id" --capture -- "${show[@]}" \
  -FarmReplay=demo -StartFrame=192 -RunFrames=1 -SaveEvery=1 -Warmup=90
run_farm_hz --run "flight-$id" --capture -- "${show[@]}" -FarmReplay=flight
run_farm_hz --run "jiande-$id" --capture -- "${show[@]}" -Farm=jiande -Shots=aisle+drone
run_farm_hz --run "peak-$id" --capture --measure -- -Detail "${peak[@]}" \
  -FarmReplay=demo -View=follow -Prime -Warmup=90 -FarmTiming
```

## 画面、光照和运动

展示参数集中在 [FarmProfile.cpp](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmProfile.cpp)。`Service` 用分区调光、刚性物体表面缓存和探针单次亮度上限 0.42 控制漂移光斑。`Gallery` 用全亮灯架，`Live` 用可随各路调光的预计算回光。显式数值选项优先。路径追踪参考限编辑器，选择展示档后加 `-PathReference`。复现固定机位时可用 `-Sample -FarmProfile=Service -FarmReplay=demo -View=stroll -RepeatPose -StartFrame=146 -Warmup=96 -RunFrames=49 -SaveEvery=3`，重复拍摄保留源帧号，PNG 按渲染步编号。

| 开关 | 作用 |
| --- | --- |
| `-Sample` 或 `-Detail` | 六米样板或整厂展示。默认加载原生场景。`-Slice` 是样板别名 |
| `-View=aisle`、`canopy`、`berries`、`drone` | 分别核对通道、果叶、微距和机体。静帧不加回放。多个静态机位可用 `-Shots=` 和加号连接 |
| `-View=harvest`、`skin`、`calyx`、`blossom`、`lens`、`diodes` | 灯下果簇、籽窝、萼片、花心、光学组件、灯珠。手动曝光偏移由展示档确定，Service 为 −6.72 EV |
| `-View=follow`、`glide`、`wind` | 跟机、推近再拉远、固定观察叶片和槽壁。建议配合 `-FarmReplay=demo`。展示桨叶默认按 `-Shutter=.01` 秒积分 |
| `-Mega -Bounce -FloorOcclusion -BedOcclusion` | 实体矩形光源用 MegaLights 光追阴影，叠加静态表面反射光。地面、天花、槽面及架底的反射源也计算遮挡 |
| `-Realtime`、`-LightDownsample=1` | 实时档调整 LOD 距离和灯光采样。可独立选择灯光采样网格 0 全像素、1 横向二分、2 双向二分。主视口仍按原分辨率生成 |
| `-LumenReflections -HitLighting` | 保留分组反射源，镜面改用 Lumen 命中点着色。动态 GI 对照改用 `-Mega -Lumen -HitLighting` 并移除 `-Bounce` |
| `-VSM -SeparatePasses`、`-RackNanite` | 前一组替换 `-Mega` 检查虚拟阴影，后一项只在编辑器中给刚性架体生成 Nanite。动态叶片保留普通网格 |
| `-TraceLOD` | 输出 `lod.csv`，按三个观察者自己的眼位、投影和包围球记录各分块的屏幕分级。可见性剔除和过渡还要看原图 |
| `-Sequence=0+192+193+324+660` | 指定源帧。跳转时重置时间历史。`-Settle=16` 让每个离散帧独立收敛，连续运动测试省略它 |
| `-StartFrame=192 -RunFrames=1 -SaveEvery=1` | 选择起点、源状态数和存图步长。默认读取至末尾，不落图 |
| `-Paced -Stride=2` | 按时间戳每两个离线源状态曝光一次。实时数据流逐条消费，测不限帧吞吐时两个参数都省略 |

在运行窗口按波浪号键打开控制台。`Farm.Light R3 0.35` 只改右侧第三层，`Farm.Light Top 0` 关闭车间灯，`Farm.Light All 1` 全开。面向通道正 X 时左为北、右为南，层号自下而上。命令行可传 `-Only=R3`、`-Only=Top`、`-Only=None` 或 `-Levels=1+1+1+1+1+1+1+1+.35+1+1+1+0`。顺序为 L1～L6、R1～R6、Top。

富阳样板的展示灯具按现场录像估计尺寸。每侧每层三排圆管，直径约 26 mm，中心距 120 mm，灯罩最低点在底板下方 46 mm。修改布局后要重导样板和回光数据。`-RackCd` 控制每米下照强度，`-Opal` 控制可见灯罩的亮度系数。圆管中间一条的 `shoulder_span` 标记同一排三管共用的上散光范围，`-Shoulder` 调整向安装面散出的比例。它随本层一起调光，预计算回光档不追加这道光。以上参数用于展示画面的相对亮度匹配，未经照度计标定。

`-ExploreCheck` 末段在同一暂停帧保存 `rack-default`、`rack-full`、`rack-off`、`rack-restored` 四组 PNG 与灯光表。双侧仰视或换机时可用 `stat RayTracingGeometry` 分别检查请求量和驻留量。样板对专用显存至少 12 GiB 的显卡将几何缓存预算下限设为 2 GiB，保留更大的既有值。

`-LightTest` 固定机位和曝光，0～38 帧依次对每组关灯、半亮、全亮，其余组保持全亮。39～51 帧依次单开，52 帧全关。每帧可对照 `lighting_XX.csv` 的光源强度与灯面驱动。间接光在导出时按灯组追踪到静态支架、墙和槽体，记录线性传递系数。运行时按开度合成反射面光源。叶片、果实、飞机不进入静态烘焙，真实场景中的动态多次反射仍是这种近似的局限。

连续运动保留 661 帧 PNG，按源顺序转成无声视频。下例为单层照明，移除 `-Only=R3` 可复测全灯。把 `wind` 换成 `glide` 可核对分级过渡。每次换新轮次，录像耗时含压缩和写盘，性能另见[GPU 核验](gpu.md)。

```bash
run_farm_hz --run "movie-$id" --capture -- -Sample "${light[@]}" \
  -FarmReplay=demo -View=wind -Only=R3 -Warmup=90 -SaveEvery=1
ffmpeg -framerate 60 -start_number 0 -i "$out/movie-$id/main_%06d.png" \
  -c:v libx264 -preset fast -crf 15 -pix_fmt yuv420p -movflags +faststart -an "$out/movie-$id/demo.mp4"
```

## 双路、工作台和 Linux

### 按装配方案成像

本机科研相机的异频装配、光照选项、工作线程与写盘实测见 [Linux UE 三路科研成像](throughput.md)。[纹理直通录像](nvenc/README.md)需重编 Linux UE 插件，旧运行包只支持 JPEG。双厂长航次仍按[平台正式对照](../platform-results.md#双厂正式对照)区分 30 Hz 和 60/30/30 Hz。

任务 9 的多路入口读取带 `resolved` 和 `rig_hash` 的冻结装配、同版本原生几何及逐时刻曝光表。原双路入口保持独立。`all` 选择已启用的相机，也可传逗号分隔的 ID 列表，记录中的到期镜头须与其匹配。多路科研原图不能使用 `-Detail` 或 `-Sample`。

```powershell
# $clip 中包含同一轮的 camera_rig.json、demo.jsonl 和 demo.bin。$runs\data 是配套原生几何。
$args9 = @('-Farm=fuyang',"-CameraRig=$clip\camera_rig.json",'-Sensors=all',
           "-Samples=$clip",'-FarmReplay=demo','-RunFrames=600','-Warmup=60','-ForceRes')
& $run -Runs $runs -Name "three-$id" -Capture -Options ($args9 + '-Research')
& $run -Runs $runs -Name "four-$id" -Game $game -Options $args9
```

省略 `-Research` 即保留主画面。另开一轮加 `-SaveEvery=1` 保存原生 PNG。离线无存图时计时至 JPEG 编码完成。每个镜头独立保留渲染目标、历史、偏心投影与曝光。校正图直接按生效的 K 渲染，原始畸变图用加宽视野和五系数反向采样。检查 `render.rc`、`render.log`、`frames.csv`、`delivery.csv` 和 `captures.csv`，按会话、镜头 ID 和序号对齐，禁止按完成顺序推断曝光顺序。队列深度含当前请求。长录制每累计约 26 万个字符就把时序行异步追加到各自的 `.csv.partial` 文件，结束时发布正式 CSV。验收时同时检查退出码、帧号完整性和未完成文件。GPU 提交到可读的延迟包括排队和渲染，不能当作纯 GPU 耗时。

`-Sensors=down` 生成 1920×1200 下视，`-Sensors=gimbal` 生成 1920×1080 云台，`-Sensors=both` 同时请求。加 `-Research` 关闭主视角的世界渲染。相机默认无时域抗锯齿，传 `-SensorTemporal` 比较时域重建。关窗时 `-Temporal` 同样作用于相机。三视角并发时单独的 `-Temporal` 只切换主视角。原生和重建均使用 100% 渲染比例。

```bash
run_farm_hz --run "dual-$id" --capture -- -FarmReplay=demo -Sensors=both -Research -Warmup=100 -Paced
run_farm_hz --run "three-$id" --capture -- -FarmReplay=demo -Sensors=both -Warmup=100
$p -m visual_simulation.ue.bench "$out/dual-$id" "$out/three-$id" --output "$out/rates-$id.json"

seq=1513+2623+4235+6918+6919+6920+6921+6922+6923+6924+6925+7973+11365
for profile in native temporal; do
    extra=()
    if [ "$profile" = temporal ]; then extra+=(-SensorTemporal); fi
    run_farm_hz --run "$profile-$id" --capture -- -FarmReplay=flight -Sensors=both -Research \
        -SaveEvery=1 -Sequence="$seq" "${extra[@]}"
done
$p -m visual_simulation.ue.optics "$samples/flight.jsonl" "$out/native-$id" \
    --reconstructed "$out/temporal-$id" --output "$out/errors-$id.json"
```

[bench.py](bench.py) 分开测量状态提交、GPU 读回、排队编码和写盘或发包。未保存的离线曝光在 JPEG 压缩结束时计为完成，磁盘或网络交付单测。首帧预热后开始计时。统计按实际完成时间排列，帧号用于核对缺失与重复。丢帧、乱序、到达间隔、源时间倍率都需结合原始 CSV 解读。详见[相机核验](optics.md)、[坐标契约](../contract.md)、[Qt 暂停、倒放和跳转](bridge.md)。

### 独立打包

```bash
run_farm_hz --run "windows-$id" --package Win64
run_farm_hz --run "win-replay-$id" --game "windows-$id" -- -FarmReplay=demo "${show[@]}"
run_farm_hz --run "linux-$id" --package Linux
```

两个打包目标单独执行。第二条命令复测第一条已归档的 Win64 版本，后续源码改动须重新打包才能生效。HZ 使用 UAT BuildCookRun，输出到 `F:\UE\Benchmarks\Task8\dist\轮次名` 并将对应架构的 tar 和日志取回。Windows 进入该轮次的 `Windows` 子目录运行 `Show.cmd`。用 `TestWindow.cmd` 在已登录的 HZ 桌面采集 1080p 窗口帧间隔，保持窗口可见并等待两轮回放结束。可将两地数据目录 `data` 和只读样本目录 `samples` 放在启动脚本旁边。缺少本地副本时脚本读取 HZ 上述 F 盘路径。仅内部使用，游戏运行库和只读样本不提交 Git。

Linux 打包需要 Launcher 中 UE 5.9 的 Linux 目标平台和匹配的 v26 SDK。仅有 clang 不能完成编译。先确认 `Engine\Binaries\Linux\UnrealGame.target` 存在。Ubuntu 取回后将 Linux.tar 解到新目录，选择实际的 Linux 游戏二进制，必要时补执行位。

```bash
dest="$out/linux-$id/stage"
mkdir "$dest"
tar -xf "$out/linux-$id/Linux.tar" -C "$dest"
export VISUAL_SIM_UE="$dest/Linux/StrawberrySim/Binaries/Linux/StrawberrySim"
export VISUAL_SIM_UE_DATA="$data"
chmod +x "$VISUAL_SIM_UE"
$p -m visual_simulation.ue.sensor --replay "$samples/demo.jsonl" --stride 2 --output "$out/loop30-$id"
$p -m visual_simulation.ue.sensor --replay "$samples/demo.jsonl" --output "$out/loop60-$id"
```

如需单测直连图像回传，在上面的 sensor 命令加 `--port 18786`，再开一个终端通过 HZ 的 `--capture --tunnel 18786 -- -StatePort=18786 -Sensors=both -Research` 连接。该模式只回放文件。隔离 SITL 不沿用这条隧道，始终在私有回环启动本机 Vulkan 进程。下视和云台按各自曝光时刻发包并保留原始 JPEG。图像效果、隐藏 Tag、偏离 refresh 的相机标定、改过的厂房或地面层会明确报错。

按[闭环准备](../README.md)构建本地仿真栈，用 sensor 的 `--sensors down`、`--sensors gimbal` 分别验证单路和双路，随后按 30、60 的顺序执行无窗口十点验收。逐轮核查实际帧数、控制周期、实时倍率、十张抓拍、录像时间线、丢帧和碰撞结果。原任务 7 的五球导轨告警仍在，不能放宽判据。运行 UE 失败时不自动替换为其他后端。

```bash
for hz in 30 60; do
    env -u DISPLAY -u WAYLAND_DISPLAY "$p" -m visual_simulation.profile_run "$out/profile-$hz-$id.jsonl" \
        batch "$data/dual-$hz.yaml" --output "$out/sitl-$hz-$id"
done
bash tests/run.sh --tests tests/visual_simulation
```

## 改动位置

- 交互层在 [FarmExplore.cpp](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmExplore.cpp)。`Cards` 分开登记场景、飞行器、模式和扩展功能，选定机型由机库和样板共用。新增内容时登记名称、预览、可用性及观察镜头，并在加载端接入相应数据。菜单绘制、命中与键盘操作分别查 `FarmMenuPaint.cpp` 和 `SFarmMenu.cpp`，画质选项查 `FarmSettings.cpp`。卡片底图为 UE 渲染原帧的 JPEG，字体为 Noto Sans CJK SC 的常规及粗体子集，见 [OFL](StrawberrySim/Content/Explore/OFL.txt)。新增中文时同步补齐两套字形。
- 扩展注册使用 `FFarmCard`。以 `Id` 区分资源，`Image` 关联 `SFarmMenu::Construct` 加载的预览，`Camera` 指定模式的首个观察机位。尚未接入的条目设为 `Available=false` 并提供 `Description`，点击只触发 `Info`，返回保留原页面、焦点和选择。设置中的工具登记在 `Cards(EFarmPage::Settings)`，场景设置和装配由各自的编辑器接管。后续要启用新内容，还需在 `FFarmExplore::Act` 接入工具动作或在 `Start/Load` 接入对应的场景、机体与状态源。
- [FarmTurntable.cpp](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmTurntable.cpp) 在独立灯组下按需捕捉机体。几何读取在 `FarmGeometry.cpp`，按偏移读取机身、云台和四组桨叶，完整校验后再换装。`M_Optics` 区分光学玻璃和透明桨叶，只有机库使用 `Studio.ush` 描述的棚灯反射。机库和回放没有共用的姿态或相机。
- `FarmTour.cpp` 在显式 `-Explore -ExploreCheck -RenderOffscreen -FarmOutput=...` 下通过 Slate 点击、拖动、滚轮和 UE 控制器事件复验机库、灯光、回放、设置及预留入口，另存测试配置。成功标志为日志中的 `ExploreCheck passed` 和退出码 0。该检查不接管桌面，显示切换仅验证确认和还原逻辑。窗口模式、系统 DPI 及物理键鼠延迟需在桌面验证。普通自动化、科研相机和状态流无需传入 `-Explore`。
- [export.py](export.py) 导出原生网格和印刷层。[presentation.py](presentation.py) 按根部将植株分块，在 [botany.py](botany.py) 调整株型、叶片与花序，在 [fruit.py](fruit.py) 调整萼片与籽窝。三档都保留 UV1、关节和扭转臂。
- [industrial.py](industrial.py) 统一构建灯具与矩形光源的尺寸和朝向。[bounce.py](bounce.py) 生成分组反射系数。[airframe.py](airframe.py) 保留 01 并提供共用装配方法。[airframe03.py](airframe03.py) 生成 03 和 04，局部坐标为前、左、上，部件用毫米建模后以米导出。[surface.py](surface.py) 生成颜色、高度、粗糙度和透光图集。
- [C++ 插件](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private) 中 FarmGeometry 加载数据，FarmMesh 构建共享网格和分级，FarmLighting 管理灯组，FarmState 处理姿态、相位与风，FarmOptics 独立投影和异步读回。FarmMode 驱动回放，FarmTiming 记录游戏线程、渲染线程和 GPU 阶段。
- [bridge.py](bridge.py) 和 [Qt 适配器](../workbench/unreal.py) 仅传状态。[sensor.py](sensor.py) 管理本机图像回传。隔离 SITL 使用显式 `video.backend: ue`，旧计划的默认后端不变。

## 旧版全厂结果边界

以下为上轮工程的历史记录。本轮六米样板的交互窗口和整厂性能需分别验证。

2026-12-25，HZ，UE 5.9.0，Win64 Development，RX 9070 XT。下表用 11 秒、661 个源状态的演示，预热后不存截图。主画质档和三视角的主画面都为 1080p。三视角使用原始几何、动态灯影和主画面 TSR。双路为原生像素，30 Hz 从源序列间隔曝光，首尾均计入。

| 模式 | 源状态/秒 | 帧时 P50 / P95 / P99 / 最大 ms | 下视 / 云台 |
| --- | ---: | --- | --- |
| 主视角细分展示 | 130.64 | 7.67 / 8.29 / 8.71 / 9.19 | 未启用 |
| 三视角全速 | 71.07 | 14.02 / 15.93 / 16.51 / 16.93 | 661 / 661 |
| 三视角定速 60 | 59.93 | 14.86 / 28.61 / 30.32 / 31.76 | 661 / 661 |
| 双路定速 30 | 30.00 | 33.34 / 33.62 / 33.81 / 34.07 | 331 / 331 |
| 双路定速 60 | 60.00 | 16.67 / 17.14 / 17.64 / 21.43 | 661 / 661 |
| 十点双路全速，13,090 状态 | 144.23 | 6.83 / 8.62 / 9.73 / 20.04 | 13090 / 13090 |

最终版上述离线曝光无缺帧，十点长测下视有一次 JPEG 完成次序颠倒。早期独立版三视角曾因队列拥堵丢 9 张，改为离线每步预留整组镜头位置，等待也计入用时。实测定速三视角为 59.93 Hz，峰值间隔跨过一个 60 Hz 周期。13 个完整入镜的 Tag 在原生和时域重建中都检出，角点中位误差为 0.40 / 1.01 px，单标记 PnP 的位置误差中位数为 60.13 / 29.33 mm，最大值为 120.20 / 181.35 mm。勿按这批选帧推断生产表现。

直连状态模式下，建德由 Ubuntu 单独求解 661 帧，HZ 在 11.00 秒收齐，第 192 帧受扰 1,236 个。另测独立版逐张同步往返 JPEG，30 Hz 每路 331 张全部送达，60 Hz 每路收齐 661 张但仅约 31.64 张/秒，积压约 9.94 秒。跨机观察优先使用状态流。

2026-12-26 已用 HZ 的 UE 5.9 Linux 目标和 v26 完成交叉打包，在 Ubuntu RTX 3080 上用 Vulkan SM6 短回放收齐两路各 6 张原生 JPEG。首次运行收尾实测约 27 秒，科研后端关闭连接后最多等待 60 秒让渲染进程退出。复查 `ue.rc`、`ue.log` 与 `delivery.jsonl`，勿把短回放计作实时吞吐或 ROS 2、SITL、视觉、录像并发验收。Windows 独立跑分、SSH 回包及原 EGL 结果仅适用于各自环境。原五球导轨最小净空 −75.024 mm 与 OpenCV 目标遮挡等未通过项见[前一轮实测](../realism.md)。
