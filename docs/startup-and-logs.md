<!-- 无人值守启动、独立服务与有界事件日志的部署和维护入口。 -->
# 启动与日志

## 地面站

在 Ubuntu 应用菜单搜索“ArduPilot 地面站（新版 V5）”，或在仓库根目录执行 `bash scripts/ground/start_ground_all.sh`。也可使用 `./scripts/ground/start_ground_v5.sh` 或 `.venv/bin/python ground_station.py`。三个入口加载同一窗口，接受 `--ui v5`。已移除的旧版入口仅在历史版本可用。

V5 的上位机通讯、摄像头、文件管理和标记校准在主窗口切换，返回「飞行控制」可继续查看航线。位姿、起降和悬停按钮常驻，飞行快捷键仅在飞行页且焦点允许时生效。
V5 默认展开事件日志，点底部标题可折叠或切换到上位机通讯日志。V5 的实机预览和 SITL 均由 Qt 绘制，无需启动 RViz2。精简安装见[部署说明](ground-station-deployment.md)，详见[界面操作与验证范围](ground-station-gui-validation.md)。

“开机自启”沿用当前用户的 `~/.config/autostart/ros2-ardupilot-ground-station.desktop`。
启用后登录 Ubuntu 桌面会启动 V5。无人值守开机需系统配置桌面自动登录。
应用菜单入口由 `scripts/ground/setup_ground_station.sh` 安装，也可单独运行
`.venv/bin/python -m ground_station_core.startup` 更新，不会启动飞机。重装时仅清理本工作区原样生成的旧菜单，将对应的已启用登录项迁到 V5。未启用时保持关闭，遇到手改项、链接或其他工作区的入口时保留文件并提示。若 V5 菜单本身已被占用，本次不迁移，仍可直接用脚本启动。

“自动连接飞机”及已确认的 GPS 原点保存到本机 `config/ground/startup.json`。
程序启动、首次连接失败和飞机重新上线时均自动尝试正式实机连接；不会自动解锁、起飞或恢复旧航点任务。
手动断开会关闭此选项；本地仿真运行时不切到实机。飞机重启后仅在未解锁时补齐原点和遥测配置。
V5 随连接状态清除和恢复实时图层。
配置恢复失败会显示警告，手动功能仍可用。

上位机通讯面板保存 URL 和编号到 `~/.config/ros2-ardupilot-ground-station/upstream.json`，
既有功能默认启动连接、断线重试。交付时应将 URL 设置为实际上位机地址。

## 飞机

保留飞控、避障、视频、Tag 四个独立服务。构建本机原生产物后，安装避障服务：

```bash
bash scripts/onboard/stop_avoidance.sh
./src/onboard_control/deploy/install_avoidance_service.sh
sudo systemctl enable ros2-ardupilot-onboard.service video-service.service
sudo systemctl disable --now odin-correction.service
```

安装器使用已构建的主项目和独立规划器；`--install-only` 仅安装，不启用或启动。
避障任一组件退出会结束该组，systemd 十秒后重启；主动停止服务不会自动重启。
`stop_avoidance.sh` 是独立运维入口，会停止对应 unit 并全机匹配进程，多工作区并行时需特别留意。
导航切换仅重启核实归属的服务或本机型的手动启动器。
各服务故障互不绑定，不更改飞控解锁或起飞逻辑。

手工停止飞行栈、主摄或校准时，脚本只清理当前工作区可确认的进程和私有后代，跳过共享下视采集进程。
systemd 仍按照各服务的 `KillMode` 处理进程组。若第一个读者由 `KillMode=control-group` 的服务启动，
停该服务可能同时中断共享采集，其他读者需重新连接。

默认重定位在 `config/aircraft/<编号>/navigation.env` 设置 `NAVIGATION_MODE=map`，
地图路径在同档案 `odin/reloc.yaml`；不写入系统环境。更新后重启飞控服务生效。
地图应为本机已保存的有效 `.bin`，其他飞机不得直接套用路径。

## 故障复盘

地面 `log/ground_station.log` 记录启动配置、连接/租约、上位机命令和任务结果；
达到 20 MiB 自动轮转，保留五个历史文件。预览重复刷新不再逐帧写相同日志。
GUI 日志按批次绘制，保留最近 8000 个文本块；当前会话的完整筛选历史由后台临时
SQLite 归档保存，内存只缓存最近事件，程序正常退出后回收临时副本。搜索仍覆盖已收集的
当前会话记录，隐藏日志不会停止接收；“清空显示”不删除源日志。磁盘不可用时明确告警
并回退内存历史。该归档使用 Python 标准库，无新增安装或构建步骤。

机载只在 FCU 连接/解锁/模式变化、离散命令结果和航点抓拍时补充身份信息；不逐控制周期落盘。
媒体记录会话起止、抓拍、上传确认和照片处理结果，可按 source、mission、waypoint 关联。

飞机若仅有易失 journal，可安装项目提供的有界持久化设置：

```bash
sudo install -D -m 0644 system/journald/ros2-ardupilot.conf /etc/systemd/journald.conf.d/ros2-ardupilot.conf
sudo systemctl restart systemd-journald
sudo journalctl --flush
```

该设置将系统 journal 保留在磁盘，预算 256 MiB、最长十四天；不下载或改变飞控自身日志。
排查可用 `journalctl -u ros2-ardupilot-onboard -u ros2-ardupilot-avoidance -u video-service --since today`，
地面媒体使用 `journalctl -u ground-media`。
