<!-- 03 机直线航段及 Tag 校准的独立采集入口。 -->
# 03 机下视录像

用于 `uav003` 下视录像。可与巡线、Tag 预检和正式校准同时使用。脚本不选择飞行策略，不下发控制命令。禁止与其他直接打开 V4L2 的独占工具同用。

首次部署须将[脚本](../scripts/diagnostics/record_downcam.py)、[共享采集端](../correction_service/correction_service/shared_camera.py)、校准服务及巡线工作进程一起更新。按[共享下视](downcam-sharing.md)重建配套接口和消费者，保留本机标定。依赖项目环境的 PyAV（`av>=14,<17`）、`correction_native` 和 `v4l2-ctl`。维护期间重启校准服务会丢失内存中的校准窗口。

在机载项目根目录、与校准服务相同的用户下运行。`--check` 只检查模块、设备权限和录像锁，不开相机。正式采集使用独立终端或临时 systemd 单元，避免断开 SSH 时退出。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv/bin/python scripts/diagnostics/record_downcam.py --check
```

明确开始时去掉 `--check`。默认最长 3600 秒，`--duration` 可改。每次新建 `~/recordings/downcam/年月日-时分秒/`，只写 MKV 视频。确认共享采集帧数持续增加。Ctrl+C、SIGTERM 或在本次目录创建 `STOP` 空文件可收尾，剩余空间低于 10 GiB 时自动停止。

`down_*.mkv` 每 30 秒分段，按实际采集时间直接封装原始 JPEG。共享采集请求 1920×1200@60，独立拉取最新帧，慢盘可丢录像帧。Tag 作业启停不会切流。录像停止只关闭自己的连接，最后一个消费者退出后设备自动释放。若启动采集的 systemd 单元整体退出，连接断开后录像会尝试重连，保留实际时间空档。设备或磁盘错误会停止录制并提示。
