<!-- 地面站、机载独立服务与可选避障的当前构建和操作入口。 -->
# 地面站

顶栏可开启“开机自启”（Ubuntu 桌面登录后启动）和“自动连接飞机”；自动连接使用原点设置中的坐标，失败后会重试。上位机通讯面板已有 WebSocket URL 配置、启动连接和断线重连。
无人值守部署、独立避障自启及日志位置见[启动与日志](startup-and-logs.md)。

## 同时查看飞行和摄像头

保持「飞行控制」在主窗口，右键顶栏「摄像头」选「独立窗口显示」，即可把视频拖到另一侧或第二块屏幕。再次右键选「集成到主窗口」可合回。飞行控制、上位机通讯、摄像头、文件管理、标记校准都可单独设置，默认集成，本机记住选择。右键顶栏空白处选「恢复默认布局」可全部合回。

关闭独立窗口仅隐藏该页，左键点击对应按钮重新显示，播放器和连接仍保留。飞行控制分窗时，航点、预览和手动面板移到独立窗口，状态、起降、制动和日志留在主窗。飞行键盘快捷键只在飞行页集成且主窗口焦点允许时生效。

## 试用虚拟摇杆

点击「手动」→「虚拟摇杆」，无需连接飞机或启动仿真。按住任一圆盘拖动，松手回中。用 WASD 操作左杆（升降、转向），同时用鼠标拖动右杆（前后、左右平移）。也可以用 IJKL 控制右杆。点击圆盘可恢复键盘焦点。

键盘杆量有 30%、60%、100% 三档，默认 60%。鼠标可用全部行程，拖动时仅接管所在杆。松开后如需用键盘继续控制该杆，请重新按键。失焦、切页或切换布局会清空杆量。

「直接」即时跟随，是默认手感。「标准」平滑推杆，松开后快速回中。「柔和」推杆更慢，使用 60% Expo 降低中心灵敏度，输入 60% 时稳定杆量约 37%，满杆仍为 100%。两杆和键鼠共用选中的手感。切档立即回中，重新按键或拖动即可比较。标准和柔和档分别显示原始输入和处理后的杆量。

**默认仅试杆。** 即使上次退出时选择了虚拟摇杆，重开也只恢复布局。飞行控制页集成在主窗口、地面站持权、已收到摇杆接口且允许手动操纵时，右上角显示「启用操纵」。仅试杆时不会打断已有任务。若只显示「仅试杆」，将鼠标悬停在按钮上查看原因。

**点击「启用操纵」后重新推杆才会接管飞行，正在执行的航点任务会被中断。** 右杆沿机头方向前后、左右平移，左杆控制升降和偏航。两个杆可以同时操作。杆量表示机载速度或偏航角速度限值的比例，保持杆位不会叠加目标速度。双杆均回中、摇杆失焦、切换手感或退出正在操纵的布局时，立即发出回中请求。只松开其中一杆时另一杆继续生效。点击「操纵已启用」可停用，制动按钮与 Space 仍遵循原飞行条件和焦点规则。

界面以 20 Hz 发送非零杆量。机载超过 250 ms 未收到有效续帧时进入悬停，原有飞行保护优先。实际制动距离取决于飞行状态。控制权更换后需重新启用。旧机载端没有独立的 `stick_intent` 接口时仍可切回经典按键。更新时地面端需重建 `guided_interfaces`，机载或隔离仿真端需同时重建 `onboard_control`，分别重启后使用。

## 飞行自检

点击顶栏「飞行自检」查看异常、等待项和通过项。展开时可用系统截图快捷键，点击主窗其他位置或按 Esc 收起。连接实机只要求机载服务在线且唯一、接口匹配和取得控制权。飞控未就绪也能保持机载连接。

落地、未解锁、空闲且高度检查满足机载要求后，地面站自动配置消息频率并确认 GPS 原点。高度一致性取飞控本地 Z 和送往飞控的外部导航 Z，限值与稳定时间由机载上报。「重新检查」刷新状态并在条件允许时重试未完成的初始化。

自检未通过时，手动和上位机起飞均被拦截。若能确认飞控在线、已落地、未解锁、无任务且持权，可在面板中选择[重启机载服务](odom-map.md#按当前定位模式重启)或[重启飞控](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md#飞控热重启)。已有维护操作时需等其结束。两种重启均需再次确认，恢复后重新自检。

## Odin 定位告警与保护

依赖 Odin 的机型开始自主控制前需收到源时间递增的有效 vision。飞行中出现「Odin 告警」时，
机载会报告异常并继续监测，告警本身不取消任务。若机载正在控制已解锁的飞机且确认定位中断、
输出持续无效或定位基准丢失，会停止姿态输出并请求 LAND。恢复信号不会续飞。
请核对实际飞控模式和落地状态。定位出错时，飞控不能保证原地垂降。判定条件见[Odin 保护](odom-map.md#odin-保护)。

## 外部接管

机载控制进程按飞控在线回报的实际模式识别接管。已武装时，除正常的 GUIDED 和程序正在执行的 LAND 外，切入其他模式会结束程序控制。程序已经观察到 LAND 后再切回 GUIDED，也按外部接管处理。机载端停止姿态输出、取消原任务和后续降落重试，本架次拒绝新的程序飞行指令。切回 GUIDED、地图恢复、恢复心跳或重新申请控制权都不能解除接管。须等飞控在线确认解除武装，下一次起飞仍需通过自检。

只拨动遥控器而实际模式未变，或切换未被进程收到时，程序无法据此识别接管。已经交给飞控的请求不能撤回，飞控自身的保护仍由飞控执行。接管记录仅在当前进程内有效。空中重启后若首次在线回报为已武装的 GUIDED，满足其余条件时可重新主动下令，旧任务不会自动续跑。

空中重启后，进程在收到新的有效飞行指令前只观察。已武装的状态和地图故障本身不会启动制动、恢复悬停或请求降落。若飞控状态先于 Odin 到达，未控制且没有已知定位身份的新进程可接收首份有效的模式、地图和设备会话信息，仍需等定位变换等条件满足。已有定位身份、已开始控制或正常地面武装时，原有坐标系锁定和飞行保护继续生效。

## odin driver

已经禁止了cloudslam话题发布，hostsdk直接发布降采样+剔除的结果
但驱动配置里sendcloudslam要开启，因为hostsdk里面要用它才能降采样
在 [host_sdk_sample.h](../drivers/odin/src/odin_ros_driver/include/host_sdk_sample.h) 搜索 xyzrgbacloud_pub_，取消发布块（含 #ifdef/#else/#endif）、两处初始化和两处成员声明的注释，再重新构建、重启 Odin 即可启用原始云。

## 航点跟踪模式

在航点面板选择「直线飞行」或「巡线」，展开「轨迹跟踪 ▸」，在「跟踪模式」里选择「路径跟随」。切回「轨迹跟踪」可继续用原来的命令生成和跟踪控制设置。默认仍是梯形速度参考与轨迹 PD+DOB。自主避障和遇障悬停沿用轨迹跟踪。

同一面板的「运动保护」适用于直线和巡线，两种跟踪模式都可选。起飞请求发出后配置锁定，降落并解除武装后才能改选。重连后以机载回读为准。地面站和机载飞行接口均需升级到 3.12。

| 选择 | 机载行为 |
| --- | --- |
| 关闭 | 关闭新增的运动监测和干预。保留原有定位、巡线和路径跟随安全检查。 |
| 仅监测（默认） | 显示并记录疑似异常、制动和恢复条件。新增保护不会改变飞行指令。 |
| 正式启用 | 限制沿程追赶。确认定位冻结、位置持续不符或沿程停滞后暂停推进，证据恢复稳定再继续。 |

**默认的轨迹跟踪在定位冻结时仍可能持续加速。** 仅监测显示「达到制动条件」时，新增保护没有接管。路径跟随自身始终按实测进度控速、横向纠偏，遇到持续停滞仍可暂停。

位置阶跃直接给出终点，正常定位下也可能超过巡航速度并出现提示。正式启用后，阶跃仍保留终点位置反馈，从起步起限制沿程前推，速度接近巡航值时逐渐收小上限。这个限制不能保证实际速度或停车距离。

即使正在制动，飞机也可能前移或后退。请检查定位状态和实际位置。定位恢复后，正式启用的轨迹跟踪先消除明显反向余速，再从当前位置重新生成剩余航段。路径跟随按当前位置重新控速。巡线若因原始定位跳变丢失已确认基准，会中止任务。若已在制动，待定位恢复后再交给悬停，需重新确认航线才能继续。

## 航点校准与巡检

**地图失效后的制动距离**。位置阶跃直接给出目标位置，不能用连续轨迹的限速参数估算它的速度。地图超时后，程序从当时的实测速度生成制动参考，停止点可能越过目标航点。隔离仿真已在两版程序中复现，见[制动对照](legacy-progress.md#地图失效后的制动距离)。请勿根据“本地制动悬停”提示推断飞机会在当前位置停住。

航点支持独立的巡检、Tag 校准标志和扩展 CSV；新点默认为普通航点。
odom 绝对坐标任务可在到点后自动校准、确认飞控融合再继续，详见[航点校准工作流](tag-waypoint-workflow.md)。

## 航点避障

避障失效会制动等待同一航点，恢复窗口0.4s，连续等待15s超时后任务失败

```bash
bash scripts/onboard/start_avoidance.sh
bash scripts/onboard/stop_avoidance.sh
```

演示移障恢复时，使用带原生规划器的[隔离圆柱场景](../visual_simulation/station.md#圆柱演示与执行路径)。在地面站「仿真详情 → 科研操作」撤除圆柱，确认读到新扫描并恢复原航点。宿主不存在仿真 ROS 话题。

## 新机部署完整地面站

1. 按[地面站部署指南](ground-station-deployment.md)准备源码、ROS 2 和编译工具，按[地面站视频依赖](../video_service/README.md#地面站视频依赖ubuntu-2404--amd64)安装 FFmpeg、v4l-utils 与 amd64 MediaMTX。
2. 在仓库根目录执行 `./scripts/ground/setup_ground_station.sh`。需要本地仿真时，按[隔离栈安装说明](ground-station-deployment.md#媒体与本地仿真)补充 MAVROS 等依赖，运行安装脚本时加 `--with-sitl`。


## 关闭防火墙

firewalld防火墙：

``` bash
sudo systemctl stop firewalld
```

禁止开机自启动

```bash
sudo systemctl disable firewalld
```

iptables防火墙

```bash
sudo service iptables stop
```

禁止开机自启动
```bash
sudo chkconfig iptables off
```

如果不想关闭防火墙，则对飞机地址添加信任
```bash
sudo firewall-cmd --permanent --zone=public \
  --add-rich-rule='rule family="ipv4" source address="192.168.112.169" accept'
sudo firewall-cmd --reload
```


```bash
ROS_DOMAIN_ID=0
ROS_LOCALHOST_ONLY=0
```

# Odin

有些已经自动配置 或 参考

https://asset.manifoldtech.cn/media/static/download/odin1/Odin1%20%E5%BF%AB%E9%80%9F%E5%90%AF%E5%8A%A8%20v1.5.0.pdf

在 `config/aircraft/<编号>/odin/` 的所选模式 YAML 中配置 Odin 输出。

# AP飞控

飞控板与伴随计算机接好后，还需配置飞控：


# 机载服务

配置统一位于 [`config/`](../config/README.md)。本机 `config/aircraft.local.env` 选择固定编号：`uav001` 为1号机、`uav002` 为2号机、`simulation` 为仿真。编辑所选档案后重启对应服务即可生效，无需为调参重新构建；系统集成源文件位于 `system/`。

## 新机载计算机部署索引

当前已验证目标是 Jetson Orin NX、Ubuntu 24.04、ROS 2 Jazzy、aarch64。更换飞机时不要复制
开发机的 `build/`、`install/` 或 x86 MediaMTX，应在新机按以下顺序原生部署：

1. 安装 ROS 2 Jazzy、MAVROS 和机载硬件驱动，原生构建 Odin 与 extnav overlay；
2. 按[机载服务最小部署指导](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)建立 sparse checkout、
   配置串口/overlay 并执行安全 smoke；
3. 人工核对 `/dev/serial/by-id` 或板载串口，不得猜测飞控设备；
4. 执行 `./src/onboard_control/deploy/install_onboard_service.sh`，一键构建并部署只负责 MAVROS、
   Odin、extnav、onboard_control 四组件的飞控 systemd unit；
5. 按[独立视频服务新飞机部署步骤](../video_service/README.md#新飞机快速部署ubuntu-2404--jazzy--arm64)
   手工安装 FFmpeg 与系统 ARM64 MediaMTX，再执行
   `./video_service/deploy/install_onboard_video_service.sh` 部署独立 `video-service.service`；
6. 若该飞机已完成下视相机内外参标定，按
   [AprilTag-Odin 修正服务](../correction_service/README.md)先部署带备份的 extnav patch，再安装
   独立 `odin-correction.service`；Tag 世界位姿未精确测量时只允许 `apply=false`；
7. 保持 `armed=false`，依次完成构建测试、隔离 smoke、MAVROS 只读状态、视频 RTSP/录像/抓拍和
   摄像头故障隔离验收，不能用进程启动成功代替硬件验证。

飞控、视频与 Odin 修正必须是三个独立 unit。两个相机服务都不能加入
`scripts/onboard/start_onboard_control.sh`，也不能通过 `Requires=`、`PartOf=` 或 `BindsTo=` 绑定飞控服务。


## 重新构建机载控制

地面开发机和飞机都在仓库根目录执行同一个命令：

```bash
./src/onboard_control/deploy/build_onboard_control.sh
```

如需同时检查依赖、运行单元测试和隔离 smoke：

```bash
./src/onboard_control/deploy/build_onboard_control.sh --verify
```

脚本按目标机系统选择其原生 ROS 发行版。它不会启动、停止或重启机载服务，也不会发送飞行
命令；当前同时构建共享飞行接口/控制器和独立 `correction_interfaces/correction_service`。
构建完成后如需让运行中的飞机加载新产物，应另行选择安全窗口重启对应服务。

## 开机自启与自动重启

飞控 unit 配置：

```text
/etc/systemd/system/ros2-ardupilot-onboard.service
```
新机必须按实际用户、工作区、ROS 与两个硬件 overlay 修改绝对路径，人工核对后再启用：

```bash
sudo systemd-analyze verify /etc/systemd/system/ros2-ardupilot-onboard.service
sudo systemctl daemon-reload
sudo systemctl enable ros2-ardupilot-onboard.service
```


机载计算机开机后：

```text
/home/<机载用户>/ros2-ardupilot-mavros-control/scripts/onboard/start_onboard_control.sh
```

地面站首次取得控制租约时建立本机发送时间基准，之后由 5 Hz 有序心跳持续刷新；命令 TTL 比较
两端自该基准起的相对流逝时间，不比较两台机器的绝对日期。因此飞机和地面站只连接到自带路由器、
完全没有互联网时，也能建立租约并执行正常作业。

若离线开机后又接入互联网，Linux/MAVROS 可能记录系统校时或 TIMESYNC 滤波器重置；应在人工解锁
前等待状态重新稳定并核对 FCU、本地位置和推力语义。外网时间始终不是建立控制权或起飞的前置条件。

MAVROS 或机载控制器退出后，启动脚本会清理整组并以失败状态退出，systemd 在 10 秒后重启。
若退出的是 Odin 或 extnav，脚本会保留仍在运行的 MAVROS 和机载控制器，以便完成定位保护。
只有本机控制器新报飞控在线、已落地、已解除武装且未在控制时，才自动结束整组并交给 systemd 重启。
地面状态未知时，先人工核实飞机状态。

通过 `systemctl stop` 主动停止服务不会触发自动重启。

飞控四组件的一键 systemd 安装入口为：

```bash
./src/onboard_control/deploy/install_onboard_service.sh
```

它会构建和验证机载包、首次生成现场环境文件、安装四组件 unit 并开启自启动；服务已 active 时
会拒绝自动更新，避免在未知飞行状态下重启。完整边界见
[机载部署指导](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)。

视频 unit 为 `/etc/systemd/system/video-service.service`，其可替换占位符模板和完整安装命令位于
[video_service/README.md](../video_service/README.md#新飞机快速部署ubuntu-2404--jazzy--arm64)。

视频服务安装器位于自己的部署目录，启停入口仍位于项目根目录：

```bash
./video_service/deploy/install_onboard_video_service.sh
./scripts/onboard/start_onboard_video.sh
./scripts/onboard/stop_onboard_video.sh
./scripts/onboard/stop_onboard_video.sh --restart
```

新飞机先按视频 README 手工安装 FFmpeg、v4l-utils 与系统 MediaMTX，再执行第一条部署配置、
媒体目录和独立 systemd unit；已有现场配置不会被覆盖。其余三条用于手动启动、彻底停止和清理
后重启。

最后一条会先彻底清理独立视频 unit、残留节点、RTSP 端口和真实摄像头占用者，再只重启
`video-service.service`；不会停止或重启飞控四组件。


## 配置

`scripts/onboard/start_onboard_control.sh` 会自动读取以下配置文件：

```text
config/aircraft/<编号>/onboard.env
```

```bash
ROS_DOMAIN_ID=0
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
MAVROS_FCU_DEVICE=/dev/serial/by-id/<已核对的飞控设备>
MAVROS_FCU_BAUD=460800
EXTNAV_OVERLAY_SETUP=/home/<机载用户>/<extnav工作区>/install/setup.bash
```

板载 `/dev/ttyTHS1:460800` 只能在逐机核对接线后使用；存在稳定 `/dev/serial/by-id` 时优先使用
后者。当前 Jetson 使用 Jazzy 的 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`；旧 Humble 目标才使用
`ROS_LOCALHOST_ONLY=0`。

云台相机镜头参数

```text
config/aircraft/<编号>/video/
```


使能端口：

永久提权：
```bash
sudo usermod -aG dialout $USER
```
重新登录后用 `id` 确认 `dialout` 已生效；不要用 `chmod 777` 把串口永久开放给所有用户。

## 一键启动

```bash
cd /home/<机载用户>/ros2-ardupilot-mavros-control
./scripts/onboard/start_onboard_control.sh
```

## 结束机载服务

```bash
cd /home/<机载用户>/ros2-ardupilot-mavros-control
./scripts/onboard/stop_onboard_control.sh
```

该入口先停止 systemd 服务，再清理从其他终端手工启动的 MAVROS、Odin、extnav、
onboard_control 和相关 RViz；只有服务 inactive 且目标进程全部退出时才返回成功。

或者在启动机载服务的脚本的终端按一次 Ctrl+C, 出现

```bash
[startup] stopping all four components...
```
后等待，直到出现成功提示。连续Ctrl+C会导致残留

## FTP服务

媒体由地面`ground-media.service`集中提供，默认匿名只读FTP端口为2121，虚拟根为媒体配置的`root/public`。
串行巡检的08最多发送一次，其中`videoPath`是已生成任务MP4在FTP根下的路径；`JPGPath`为同会话照片目录。
生产环境按已配置的地面FTP主机/端口下载该路径，不使用飞机旧`/home/share`或HTTP下载URL。

```bash
curl "ftp://<ground-ip>:2121/uav002/<session>/<video-id>.mp4" -O
```

安装、文件管理与自动原片处理见[视频服务说明](../video_service/README.md#地面集中媒体服务)。

# 远程桌面

Ubuntu2404 remmina远程桌面

## 桌面共享

1. 终端输入`seahorse`，左上角加号添加“密码密钥环”，名称为“Login”，用户名 密码 均留空，直接点continue；
2. 右键Login密钥环，设为默认
3. 设置-系统-远程桌面：打开桌面共享，关闭远程登录；
4. 设置-系统-用户 开启自动登录

远程过去可以直接进桌面，不需要密码，可以同时远程+连接显示器操作
需要显卡欺骗器

## 远程登陆

1. 设置-系统-远程桌面：打开桌面共享，关闭远程登录；
2. 设置-系统-用户 关闭自动登录

远程后会顶掉旧会话，开启新会话；每次登陆需要密码
不需要显卡欺骗器。不能同时远程+连接显示器操作



# 路由器组合

## 组合方式1 LAN-LAN / AP模式

主从路由器均使用主路由器ip，所有设备同一子网

使用此方法桥接，连接主路由器或从路由器的所有设备都将使用主路由器分发的ip。
因此，从路由器接入不同主路由器时，连接从路由器的设备ip会发生变化。

1. 用牙签长按从路由器 RESET 按钮5秒后松开，等待路由器恢复出厂设置并重启
2. 网线连接电脑与从路由器的LAN口，浏览器输入`tplogin.cn`或`192.168.1.1`进入管理界面。主从路由器不需要连接
3. 应当出现设置用户名与密码。否则是恢复出厂设置失败
4. 设置：
   + 无关选项点击“暂不设置”
   + 至少一个LAN口
   + 设置此LAN的ip为与主路由器在同一网段的不同ip。例如`192.168.1.2`
   + 保存并重启
5. 从新设置的ip进入从路由器管理界面
6. 关闭从路由器的所有DHCP服务
7. 将主从路由器LAN口用网线相连
8. 电脑wifi连接从路由器，验证能通过主路由器连接互联网。并验证ip地址与连接主路由器时一致。

## 组合方式2：二级路由，WAN动态IP

配置从路由器分发静态ip，从路由独立子网

使用此方法桥接，即使从路由器接入的主路由器发生变化，连接从路由器的设备的ip将总是保持不变。
在连接不同主路由器之后，从路由器不需要修改任何设置，只需要查看从路由器ip并在主路由器配置静态路由
从路由器再次接入同一个主路由器时，自身ip可能会变化

1. 从路由器LAN模式设置为“手动”，设置ip例如`192.168.112.1`
2. 打开从路由器DHCP服务, 自行配置开始与结束地址并确保无冲突
2. 将主路由器LAN口与从路由器WAN口用网线连接
3. 设置从路由器WAN口为“动态IP”，刷新并记录其ip地址，例如`192.168.1.100`
4. 配置主路由器 高级设置-静态路由，添加规则：
   + 目的地址：`192.168.112.0`
   + 子网掩码：`255.255.255.0`
   + 出接口：LAN
   + 下一跳：`192.168.1.100`
5. 测试主路由器能否ping通从路由器；能ping通即为成功

## 组合方式3：二级路由，WAN静态IP

配置从路由器自身静态ip，从路由独立子网，WAN地址固定

使用此方法桥接，除了从路由器分发给设备的ip不变以外，从路由器再次接入同一个主路由器时，自身ip也不会变

1. 从路由器LAN模式设置为“手动”，设置ip例如`192.168.112.1`
2. 打开从路由器DHCP服务, 自行配置开始与结束地址并确保无冲突
2. 将主路由器LAN口与从路由器WAN口用网线连接
3. 设置从路由器WAN口为“静态IP”，例如`192.168.1.100`
4. 配置主路由器 高级设置-静态路由，添加规则：
   + 目的地址：`192.168.112.0`
   + 子网掩码：`255.255.255.0`
   + 出接口：LAN
   + 下一跳：`192.168.1.100`
5. 测试主路由器能否ping通从路由器；能ping通即为成功



## 设置ip后无法登陆管理界面

解决方法：

手动设置电脑ip，使之与从路由器处于同一个网段. 例如从路由器ip为`192.168.1.2`, 则设置电脑ipv4：

+ ip：`192.168.1.X`（X不等于2）
+ 子网掩码：`255.255.255.0`
+ 网关：`192.168.1.2`
+ DNS等：不用填

然后浏览器登陆`192.168.1.2`即可 （登陆`tplink.cn`可能不行）


# Jetson固件

## 完全重装

Nvidia SDK Manager

1. 向jetson刷某个版本的ubuntu, 需要安装有对应版本ubuntu的上位机
2. 勾选Jetson Orin NX 16GB, 取消勾选Host Computer
3. Direct flash
4. 全选

## 有硬盘

1. 确认原硬盘所在Jetson的Jetpack版本
2. 新Jetson刷写同版本Jetpack, 只勾选第一个 Jetson OS （bootloader and xxx drivers）
3. 替换硬盘

不同Jetpack的Jetson直接换硬盘是无法进系统

### 上位机仿真巡检

支持 V2.2 的 `id`、毫秒时间戳与实机/仿真 `type` 区分。手动启动 SITL 后，上位机可反复执行直线巡检，并通过与实机相同的 RTSP/FTP 入口测试样例媒体；参见[仿真巡检说明](simulation-workflow.md)。

## 重要记录

1. 为什么vlc无法拉流RTSP：apt install 的 apt版 vlc 没有将RTSP模块编译进去

解决方法：

```
sudo snap install vlc
snap run vlc
```

snap版有相关模块

2. 摄像头运动模糊 可能与曝光时间有关

```
v4l2-ctl -d /dev/video0 \
  -c auto_exposure=1 \
  -c exposure_time_absolute=20
```

qv4l2 obsstudio
缩短曝光时间+增大Gain

一组好的参数 曝光时间 25; gain 200

3. 生产环境中的航点任务，第一个航点与最后一个航点总是位于机库正上方某高度。这样 在起飞后直接执行航点即可完成全部任务并返回机库上方，然后可直接执行降落指令。
