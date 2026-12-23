<!-- 03 机直线航段及 Tag 校准的独立采集入口。 -->
# 03 机下视录像

仅用于 `uav003` 直飞加 Tag 校准。脚本不选择飞行策略，不下发控制命令。不要与巡线或其他独占下视相机的工具同用。

首次部署需将 [脚本](../scripts/diagnostics/record_downcam.py)、修正服务的 [node.py](../correction_service/correction_service/node.py) 和 [camera_priority.py](../correction_service/correction_service/camera_priority.py) 一并同步。机载用原工作区构建 `correction_service`，在地面、无任务且尚未开始校准时让 `odin-correction.service` 加载新版。重启会丢失服务内存中的校准窗口。依赖项目环境的 PyAV（`av>=14,<17`）、`correction_native` 和 ROS 2 Jazzy。无需重建飞控节点。

在机载项目根目录、与校准服务相同的用户和 ROS domain 下运行。先在命令末尾加 `--check` 检查依赖、设备权限和服务交接能力，检查不会打开相机。正式采集用独立终端或临时 systemd 单元，避免断开 SSH 时退出。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv/bin/python scripts/diagnostics/record_downcam.py --check
```

明确开始时去掉 `--check`。默认最长 3600 秒，`--duration` 可改。每次新建 `~/recordings/downcam/年月日-时分秒/`，只写 MKV 视频。确认直采帧数持续增加。Ctrl+C、SIGTERM 或在本次目录创建 `STOP` 空文件可收尾，剩余空间低于 10 GiB 时自动停止。

`down_*.mkv` 每 30 秒分段，直接封装 JPEG。直采请求 1920×1200@60，使用原生最新帧，不保证无丢帧。Tag 取用设备前录制器关闭 UVC，转收校准节点选出的 JPEG，当前配置约 10 Hz，释放后恢复直采。开关流及 ROS 发现期间可能有空档。
