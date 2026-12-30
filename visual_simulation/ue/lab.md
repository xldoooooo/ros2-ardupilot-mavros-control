# 实验室开发

插件的 `Private/LabBuilding.cpp` 用 UE 厘米坐标，X 从维修台一端指向控制台一端，Y 从货架指向窗侧，Z 从地砖面向上。软垫厚约 2 cm，覆盖 X 350 到 1450，单块约 1 m，地砖约 60 cm。两侧各六台动捕，两端横梁各两台。

- `LabPlan.h` 的 Cut 为三联台斜墙在相邻两边的进深，按砖缝估算为 242 cm。地面、吊顶、控制台和相机共用边界。改变进深时同步检查最后一扇窗、吊顶灯带和 `Lab.ush` 中的墙面遮蔽。防护网的褶皱在 `LabNets.cpp`，绳结和抗锯齿在材质中。`LabExterior.cpp` 的街区地面位于 Z −2400。楼群和天空为合成景观。
- `LabBuilder` 将盒、杆、环、面按材质合并。设备见 `LabEquipment.cpp`，工作台和外设见 `LabOffice.cpp`，主机见 `LabPC.cpp`。屏幕均为自绘，没有使用现场影像贴图。
- `LabRoom.cpp` 组装设备、顶灯和窗侧补光，并生成 60 Hz 的本地演示轨迹。`LabEdit.cpp` 维护布局、取景点和保存。组号对应隐藏掩码的低 12 位，变更时同步更新地面遮蔽。调整池、箱、货架位置时对应修改 `Shaders/Lab.ush` 的地面范围。
- `FarmExplore` 负责场景切换、观察和回放。新场景沿用现有机型和灯光组件。启动参数 `-Explore -ExploreLab` 直接进入，`Lab.cmd` 同时选择实时光栅。
- 改动 `Lab.ush` 或实验室材质图后用下列第一条命令重建，并保留生成的 `Content/Farm/M_Lab*.uasset`。修改界面文字时按[字体说明](menu_fonts.md)核对字形。

在 HZ 仓库根目录运行。每轮选择新的 Name，`$data` 指向含 fuyang 样板及 aircraft 的数据根目录。

```powershell
$run = '.\visual_simulation\ue\StrawberrySim\Source\run.ps1'
$runs = 'F:\UE\Benchmarks\Lab'
& $run -Runs $runs -Name LabMaterials01 -Materials -Options @('-LabMaterials')
& $run -Runs $runs -Name LabVerify01 -Capture -Options @('-Explore','-ExploreCheck','-LabCheck','-FarmRaster','-noraytracing',"-FarmData=$data")
```

独立包用 `-Game 包名` 代替 `-Capture` 并省略 FarmData。桌面交互复测还需 `-Window` 和选项 `-LabWindowCheck`。测试在新输出目录保存布局，检查菜单、各组显隐、航线终点和重播，成功写出 `explore-check.txt`。用 pool.png 和 mats.png 对照移除结果，pc.png 和 pulse.png 对照呼吸灯。window、street、sky 三张分别看平视、俯视与仰视。console、mesh、ceiling、wood 和 floor 用于局部复核。

在上面检查选项中加 `-LabBench`，截图后测窗边、飞行区和工位三段移动镜头。只跑移动取样用 `-LabBenchOnly`，该模式完成进场后直接取样，省略编辑和重播检查。测量时关闭限帧和垂直同步，每段预热 60 帧、统计 240 帧。lab-bench.csv 记录实际视口、渲染百分比、TSR 历史百分比、平均 FPS 和帧间隔。数据来自客户端帧循环，桌面和离屏分开比较。实验室用 100% 的时序历史缓冲区，退出场景恢复原设置。