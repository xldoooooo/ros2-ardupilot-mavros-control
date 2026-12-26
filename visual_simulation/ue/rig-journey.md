# 机库装配跨进程回归

[rig_journey.py](rig_journey.py) 在同一个 Windows 独立包上串行启动三次离屏探索。首次用机库卡片从 01 换到 03、04，修改右云台并保存四路。第二次直接打开四路，恢复三路并应用。第三次验证恢复结果。三次启动都从主菜单进入，不传机型捷径，自动读回之前不点击机型预设、导入或重载。

## 运行

在仓库根目录使用项目 Python 3.12 和 Pillow。准备包含新检查代码、样板数据、机型、预设和回放的 Windows 包。将游戏名换成本次已打包的目录名，批次根目录需与打包时相同。每次运行按一个全新编号生成目录，旧目录保留。

~~~powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$runs = 'F:\UE\Benchmarks\Task9\Art-20261226-1331'
$game = 'win-rig-journey'
$check = 'visual_simulation\ue\rig_journey.py'
& $py -B $check --runs $runs --game $game --run
if ($LASTEXITCODE) { throw '装配路径失败，按输出的会话目录定位失败步骤' }
~~~

有配套的投影点文件时，可在运行命令末尾加 `--projection <路径>`。传入的批次根与投影路径使用不含空格的本地路径，以兼容 [run.ps1](StrawberrySim/Source/run.ps1) 的参数传递。

只读复核时，将下行会话名换成运行开始时打印的实际目录名。复核不启动 UE。

~~~powershell
$session = 'rigui-此处填写运行打印的32位编号'
& $py -B $check --runs $runs --game $game --audit $session
if ($LASTEXITCODE) { throw '装配证据复核失败' }
~~~

## 检查顺序

| 进程 | 操作及证据 |
|---|---|
| save | 依次选 01、03、04。在机库、场景装配和预览分别截屏。04 右云台关节 X 初始角设为 12°，核对另外两路位姿保持。复制右路后将副本光心 X 设为 35 mm，避免与原镜头重合。另存 shifted-04.json，再应用至 active-04.json。拍下四路并正常退出。 |
| reopen | 在任何重载操作前留存打开的四路方案和四张抓拍。校验机库与场景中的装配均与上次应用一致。再选机型预设，点击应用，拍下恢复后的三路并退出。 |
| restored | 重新启动验证上次恢复的三路仍与出厂预设一致。确认已应用方案和另存副本都没有被这次只读检查改写。 |

每个进程使用独立的 `-Runs` 下运行名和 FarmOutput。只有显式 `-Explore -ExploreDefaults -ExploreCheck -RigCheck -RenderOffscreen` 可进入此检查，`-RigJourneyRoot` 限定为带随机身份文件的本批次新目录。个人设置、项目 Saved 和其他验收目录都不作为方案来源。运行器只归档游戏生成的装配，不向 Rigs 写入方案。

## 证据位置

- `rigui-编号/Rigs` 保留已恢复的 active-04.json、四路副本 shifted-04.json 和 24 张镜头原图。evidence.json 汇总进程号、按路图像摘要、25 张界面截图摘要与 8 位 RGB 平均绝对差。
- 同级 `rigui-编号-save`、`-reopen`、`-restored` 各有 journey.csv 记录操作顺序，lenses.csv 对应镜头、帧、时间和文件名。打开时的装配来自编辑器内存，保存为同名 JSON 便于与原始方案逐字段比对。active-at-exit.json 是进程退出后归档的原文件。
- 三段分别要求 render.rc 为 0，explore-check.txt 为 passed，进程号相异，执行时间无重叠。若中途失败，保留当次运行文件。修复后重新运行会生成新编号。
- 此处用样板第 0 帧固定画面检查交互。地面 Tag、原速三路视频、桌面实键鼠、原生科研数据和全程性能应另行实测。原有 `-RigCheck` 同进程导入回归仍可单独执行。
