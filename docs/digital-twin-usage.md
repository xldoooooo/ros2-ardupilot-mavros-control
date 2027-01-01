# 在 ground_station 打开数字孪生

在开发机应用菜单启动 **ground_station**，或在仓库根目录运行 `bash scripts/ground/start_ground_station.sh`。如果只看离线资料，先确认地面站原有的「自动连接」偏好已关闭。只做隔离仿真也可用应用菜单的「隔离仿真」动作，见[原窗口说明](../visual_simulation/station.md#在原窗口启动)。

## 日常操作

1. 在飞行页「启动仿真」「连接实机」旁点击 **数字孪生**。文字部分开关独立的 UE 窗口，右侧小箭头打开菜单。状态见按钮，悬停或展开菜单查看原因。首次启动要核对资源并装载场景，主窗仍可操作。
2. 未连接时先选「预览或实机相对场景」与「机型与装配」。默认读取上次的仿真选项。「富阳十点」是简化几何，「富阳草莓」和「建德草莓」是单廊，五廊和自定义布局各有独立摘要。UE 会显示未连接。观察开关不会启动飞控、建立实机连接、申请控制权或打开科研相机。
3. 点击原有的「启动仿真」后，以当前隔离会话的冻结输入为准。可以选择无图、OpenCV、EGL 或 UE 科研成像。观察窗可在待机、仿真飞行或落地后开关。重开会从本次仿真记录恢复当前连续段的航迹和物理状态。主窗关掉观察后立即恢复按钮，再开时会等旧进程释放图形资源。
4. 使用已连接实机时，观察跟随当前地面站状态。位置、姿态、速度为机载估计。界面显示最近样本的接收年龄，姿态和位置按预览缓冲插值。切换飞机、连接代次、定位系或地图会撤销旧轨迹和绑定。失效时停止使用末帧，先检查原窗遥测和定位。**实机解锁和起飞仅限用户手动操作。**
5. 「图层」可分别切换计划航线与航点、执行路径、控制参考、已飞轨迹、Tag、巡检目标和状态。障碍与点云默认关闭，按需使用已有预览来源。旁观其他站点的活动任务、票号或持权代次不符时，隐藏无法确认归属的本地航线。没有传感器反馈时保持未知或示意。

| 想看什么 | 操作与限制 |
| --- | --- |
| 自由漫游 | 在「视角」选择自由漫游。UE 窗口获得焦点后用 WASD 移动、Q 降 E 升、按住右键转动、滚轮调速、Shift 加速。按键只移动观察视点 |
| 跟随、俯视、机头、相机 | 直接选视角。UE 内 F2 本地轮换，地面站下次选择覆盖本地视角。换机后原镜头不可用时回到跟随。F1 切换状态显示。视角不会改变实际云台或采集配置 |
| 机型 | 01、03 支持下视和单巡检，04 支持下视及左右巡检。以装配启用的镜头为准。02 采用 refresh 下视模型和 01 示意机身。没有可信身份时按未知机体显示 |
| 识别来源 | 实机只从已连接视频服务的规范路径提取编号提示，也可手选。手选和视频提示冲突时显示冲突并撤销机型配准。控制权来源 ID、BIN 文件名和回放虚拟镜头均不能确认机号 |
| 相机几何 | 视点采用 FCU 中心、安装变换和水平视场。观察画面带 HUD 和显示优化。核对像素、畸变或曝光请用[原片与离屏重绘](digital-twin-video.md) |

## 记录、回放和相对配准

- 仅在用户选中「保存实机只读快照到本机」且观察开启时，保存投影值到 `visual_simulation/local/digital-twin/runs/<UTC时间-编号>/telemetry.jsonl`。每个观察进程最多 192 MB，达到上限或写入失败只停止录制。文件保留位置、时间、计划、定位段和可见图层，按飞行资料管理。它不包含视频、原始服务地址和控制客户端。配准文件需单独保存。
- 在没有活动连接时，选「打开实飞 BIN 或快照…」并指定从 1 起算的 BIN 航次，或选「打开仿真记录目录…」并选择含 `manifest.json` 的已归档目录。菜单可暂停、从头回放或返回活动来源。BIN 仅有日志估计和源时钟。SITL 回放按记录真值、装配与历史输入重建。快照自动恢复内置场景和机型，私有布局需先选择同版文件。
- 有效估计且机型已知时，选「相对配准…」。输入任务系到场景 ENU 的平移（米）和绕 +Z 逆时针偏航（度），或填单锚点与已知偏航，或用多组同名 Tag 求解。先核对轴向、FCU 静置高度、地面基准和地图版本，再查看 RMS、最大残差和留一结果。保存与载入均需显式操作，身份不符不能应用，菜单可撤销。
- 现场仅有 XY 依据的 Tag 画在场景地面，高度为示意。同一路径原地替换地图无法单凭路径摘要识别，应撤销后重新核对。模板尺寸含估算，未现场复核时始终只供相对展示。**禁止据此判断实飞净空、碰撞或可飞区域。**

## 资源与退出

缺少包、摘要不符、驱动不可用等错误会显示在飞行页，保留 Qt 航线预览和其他功能。观察和离线重绘不会自动生成缺少的 GLB。自定义布局需要按下文的 `--layout` 步骤准备配套资产。

查看 `visual_simulation/local/digital-twin/runs/<编号>/<尝试序号>/viewer.log` 与 `twin-status.json`。工作进程异常另查该编号下的 `error.log`。异常退出最多重试两次，正常关闭不会强制重启。

本机 UE 和科研采集共享硬件。双 UE 并发时保留 1920×1080 窗口和 HUD，观察场景内部约 960×540，科研输出规格不变。显示「科研排队 · 观察降帧」时观察上限从 31 降到 15 FPS，积压消退后自动恢复。若持续繁忙，优先关闭观察或改用杭州端。重开需要重新加载场景，本轮实测约十几至二十多秒。

详见[技术方案](digital-twin.md)、[实测与限制](digital-twin-acceptance.md)、[视频对照](digital-twin-video.md)和[独立航次比较](digital-twin-parallel.md)。

## 开发机一次性准备

已安装时无需重复。普通地面站不依赖 UE。观察端沿用[仿真依赖](../visual_simulation/README.md#按需安装)和项目 `.venv`，Linux 本地窗口需要桌面和可用的硬件 Vulkan 驱动。`vulkaninfo` 缺失时由 UE 自检。只做静态预览和离线回放无需启动 ROS 图。运行 SITL 另按[隔离构建说明](../visual_simulation/integration.md)核实飞控、控制器和接口。所有构建、导出、传输按[容量约定](../visual_simulation/storage.md)在实际写入盘预留。

1. 在具备 [UE 5.9、Linux 目标和 v26 SDK](../visual_simulation/ue/README.md#独立打包) 的杭州开发副本中构建。保留插件、`Shaders`、`Content/Farm`、`Content/Explore` 和源文件。先在 Ubuntu 用 `.venv/bin/python -B -m visual_simulation.ue.menu_fonts --check` 核对随仓库提交的中文字体。以下命令从 PowerShell 的 StrawberrySim 工程目录执行。运行名必须未使用，保留原有 UE 工程及其他实验。

   ```powershell
   $runs = 'F:\UE\Benchmarks\TwinDev\Runs'
   $id = Get-Date -Format yyyyMMddHHmmss
   .\Source\run.ps1 -Runs $runs -Name "linux-$id" -Build -Package Linux -LinuxShipping
   Get-FileHash "$runs\linux-$id\Linux.tar" -Algorithm SHA256
   # 可选的远程观察端
   .\Source\run.ps1 -Runs $runs -Name "win-$id" -Build -Package Win64 -WinShipping
   ```

2. 检查构建端 `package.rc` 为 0，按[双机交接](../visual_simulation/ue/README.md#双机交件)取得可信的 Linux.tar 和构建端给出的完整 SHA-256。在 Ubuntu 仓库根目录运行下列命令，先设置 `ARCHIVE` 和 `SHA256`。支持分开执行 `--archive`、`--base` 和多次 `--layout`。安装器拒绝覆盖已有版本。升级前关闭使用该版本的观察和成像，核对旧目录归属再移出。

   ```bash
   .venv/bin/python -B -m visual_simulation.factory.dynamics --build
   .venv/bin/python -B -m visual_simulation.twin.install --archive "$ARCHIVE" --sha256 "$SHA256" --base
   .venv/bin/python -B -m visual_simulation.twin.install \
     --layout visual_simulation/layouts/fuyang.json \
     --layout visual_simulation/layouts/jiande-04.json \
     --layout visual_simulation/layouts/pair-closed.json
   ```

3. 默认根目录 `visual_simulation/local/digital-twin/` 下的 `Linux/` 存放程序与相邻的 `digital-twin.json`。`data/legacy/` 是两地单廊、机身和纹理。`data/<布局摘要>/` 是同版原生层，也可链接到已核验的现有导出根。私有布局用 `--layout 文件` 导出并在菜单导入同版布局。各布局由修订与内容摘要核对，目录名仅用于管理。
4. 临时选用其他观察包时，`VISUAL_SIM_TWIN_UE` 指向 Linux Shipping **可执行文件**，`VISUAL_SIM_TWIN_DATA` 为用冒号分隔的数据根。默认包缺失时也会检查既有 `VISUAL_SIM_UE` 及 `VISUAL_SIM_UE_DATA`，仍要求观察协议和匹配资源。隔离站手动 UE 科研成像只在没有显式科研配置时尝试默认安装，不读取观察端覆盖项。

### 杭州 Windows 可选窗口

先把同版原生资源按上述目录层次放在构建端的 `$runs\data`。保留 Win64 解包目录和对应工程的 `Source`，其中包含启动与容量检查脚本。地面站先勾选「杭州 Windows 只读观察」并打开数字孪生。见到等待杭州窗口的提示后，在杭州登录桌面双击 `$runs\dist\win-<编号>\Windows\Twin.cmd`。接收端会读取首个完整包的头、验证已安装的场地和机体，再启动窗口。换源重启隧道后，若窗口已退出可再次双击。

两端通过已配置的直连网线 SSH 使用回环 18785。无需手工分配端口。不转发 ROS、视频、科研请求或控制回执。工作台正在占用同一远程观察端口时改用本机，保留原实验。只有接收端能确认自己的画面与帧率。关闭地面站观察会撤掉转发，远程窗口断链后有一段重连等待时间。
